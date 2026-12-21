// Independent saved-map relocalization.
//
// This process owns no tracking. It takes stereo camera frames, asks the VSLAM
// library for native or CosPlace + ALIKED relocalization against a saved map and
// publishes each verified physical-left camera pose with the stamp of the
// image it was computed from. navigation_bridge pairs that pose with the VIO
// pose of the same image and owns map -> odom, the navigation state and the
// detection of VIO jumps, so local tracking is never modified from here.

#include <spacemit_vslam.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <rmw/qos_profiles.h>
#include <sys/sys_api.h>
#include <sys/vb_api.h>

#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <filesystem>  // NOLINT(build/c++17): This target requires C++17.
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <mpp_msgs/msg/mpp_video_frame_desc.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "vio/dma_import_audit.h"
#include "vio/imported_buffer.h"
#include "vio/query_schedule.h"
#include "vio/rig_calibration.h"

namespace vio
{

using Frame = mpp_msgs::msg::MppVideoFrameDesc;
using StereoSyncPolicy = message_filters::sync_policies::ExactTime<Frame, Frame>;

namespace
{

// The SDK resolves empty model paths from the environment and installed assets,
// even replacing a zero top_k with its own default. A path below a non-directory
// disables that lookup on Linux without mutating another node's environment.
constexpr const char* kDisabledPlaceConfig = "/dev/null/cosplace.yaml";

/** Select native descriptors or validate and bind the complete learned model set. */
void ConfigureQueryModels(localization::Options& options, const std::string& config,
    const std::string& model, const std::string& manifest, int top_k)
{
    if (config.empty() && model.empty() && manifest.empty())
    {
        options.extract_query_features = false;
        options.place.config = kDisabledPlaceConfig;
        options.place.top_k = 0;
        return;
    }
    if (config.empty() || model.empty() || manifest.empty())
        throw std::invalid_argument("Set cosplace_config_file, cosplace_model_file and "
                                    "aliked_manifest_file together, or omit all three");
    if (top_k < 1 || top_k > 100)
        throw std::invalid_argument("cosplace_top_k must be in [1, 100]");
    for (const auto* file : {&config, &model, &manifest})
        if (!std::filesystem::is_regular_file(*file))
            throw std::invalid_argument("missing relocalization model file: " + *file);
#if !SPACEMIT_VSLAM_HAS_COSPLACE
    throw std::runtime_error("CosPlace + ALIKED requires a CosPlace-enabled VSLAM SDK "
                            "and the stereo matching runtime at build time. "
                            "For a native descriptor map, omit all three model files.");
#else
    options.extract_query_features = true;
    options.mapping.learned_feature_manifest = manifest;
    options.place.config = config;
    options.place.model = model;
    options.place.top_k = static_cast<std::uint32_t>(top_k);
#endif
}

QuerySchedule::Duration Seconds(double value)
{
    return std::chrono::duration_cast<QuerySchedule::Duration>(
        std::chrono::duration<double>(value));
}

std::int64_t StampNs(const builtin_interfaces::msg::Time& stamp)
{
    return static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

const char* StatusName(localization::OperationStatus status)
{
    switch (status)
    {
    case localization::OperationStatus::kSucceeded:
        return "MATCHED";
    case localization::OperationStatus::kNotFound:
        return "NOT_FOUND";
    case localization::OperationStatus::kUnsupported:
        return "UNSUPPORTED";
    case localization::OperationStatus::kStaleObservation:
        return "STALE";
    case localization::OperationStatus::kFailed:
        break;
    }
    return "FAILED";
}

}  // namespace

class RelocalizationNode final : public rclcpp::Node
{
public:
    RelocalizationNode() : rclcpp::Node("relocalization")
    {
        const auto left_topic =
            declare_parameter<std::string>("left_topic", "/camera/left/frame_desc");
        const auto right_topic =
            declare_parameter<std::string>("right_topic", "/camera/right/frame_desc");
        const auto calibration_file = declare_parameter<std::string>("calibration_file", "");
        const int image_width = declare_parameter<int>("image_width", 0);
        const int image_height = declare_parameter<int>("image_height", 0);
        map_directory_ = declare_parameter<std::string>("map_directory", "");
        map_frame_ = declare_parameter<std::string>("map_frame", "visual_map");
        camera_frame_ = declare_parameter<std::string>("left_camera_frame", "left_camera");
        const auto pose_topic =
            declare_parameter<std::string>("pose_topic", "/localization/map_pose");
        const auto status_topic =
            declare_parameter<std::string>("status_topic", "/localization/status");
        const auto navigation_state_topic = declare_parameter<std::string>(
            "navigation_state_topic", "/navigation/localization_state");
        const auto cosplace_config = declare_parameter<std::string>("cosplace_config_file", "");
        const auto cosplace_model = declare_parameter<std::string>("cosplace_model_file", "");
        const int cosplace_top_k = declare_parameter<int>("cosplace_top_k", 5);
        const auto aliked_manifest = declare_parameter<std::string>("aliked_manifest_file", "");
        const double query_interval = declare_parameter<double>("query_interval_sec", 0.2);
        const double reference_interval =
            declare_parameter<double>("reference_query_interval_sec", 1.0);
        const double recovery_after =
            declare_parameter<double>("reference_recovery_after_sec", 10.0);
        const double recovery_interval =
            declare_parameter<double>("reference_recovery_interval_sec", 0.2);
        const int maximum_query_age_ms = declare_parameter<int>("maximum_query_age_ms", 4000);
        const int queue_depth = declare_parameter<int>("queue_depth", 2);

        for (double value : {query_interval, reference_interval, recovery_after, recovery_interval})
            if (!std::isfinite(value) || value < 0.0 || value > 600.0)
                throw std::invalid_argument("query intervals must be finite and in [0, 600] s");
        if (calibration_file.empty() || map_frame_.empty() || camera_frame_.empty() ||
            pose_topic.empty() || status_topic.empty() || maximum_query_age_ms < 1 ||
            maximum_query_age_ms > 60000 || queue_depth < 1)
            throw std::invalid_argument("invalid relocalization parameters");
        if (!std::filesystem::is_directory(map_directory_))
            throw std::invalid_argument(
                "map_directory must be an existing saved map: " + map_directory_);
        localization::Options options;
        ConfigureQueryModels(
            options, cosplace_config, cosplace_model, aliked_manifest, cosplace_top_k);
        const auto capabilities = localization::Session::GetCapabilities();
        if (!(capabilities & static_cast<std::uint64_t>(localization::Capability::kRelocalization)))
            throw std::runtime_error(
                "the VSLAM library was built without saved-map relocalization");

        schedule_ = std::make_unique<QuerySchedule>(Seconds(query_interval),
            Seconds(reference_interval), Seconds(recovery_after), Seconds(recovery_interval));

        const LoadedRig loaded =
            LoadRigCalibration(calibration_file, false, image_width, image_height, 0.0F, "");
        width_ = loaded.rig.cameras[0].intrinsics.image.width_px;
        height_ = loaded.rig.cameras[0].intrinsics.image.height_px;

        options.input_mode = localization::InputMode::kStereo;
        options.asynchronous_processing = false;
        options.mapping.enabled = false;
        options.mapping.observation_retention_ms = static_cast<std::uint32_t>(maximum_query_age_ms);

        InitializeMpp();
        try
        {
            session_ = std::make_unique<localization::Session>(loaded.rig, options);
        }
        catch (...)
        {
            ShutdownMpp();
            throw;
        }

        pose_pub_ = create_publisher<nav_msgs::msg::Odometry>(
            pose_topic, rclcpp::SensorDataQoS().keep_last(queue_depth));
        status_pub_ = create_publisher<std_msgs::msg::String>(
            status_topic, rclcpp::QoS(1).reliable().transient_local());
        if (!navigation_state_topic.empty())
        {
            navigation_state_sub_ = create_subscription<std_msgs::msg::String>(
                navigation_state_topic, rclcpp::QoS(1).reliable().transient_local(),
                [this](std_msgs::msg::String::ConstSharedPtr message)
                {
                    const auto end = message->data.find_first_of(": \t\r\n");
                    const bool localized = message->data.substr(0U, end) == "LOCALIZED";
                    if (localized != navigation_localized_.exchange(localized))
                        RCLCPP_INFO(get_logger(), "Navigation is %s",
                            localized ? "LOCALIZED" : "not LOCALIZED");
                });
        }
        auto qos = rmw_qos_profile_sensor_data;
        qos.depth = static_cast<std::size_t>(queue_depth);
        left_sub_.subscribe(this, left_topic, qos);
        right_sub_.subscribe(this, right_topic, qos);
        sync_ = std::make_unique<message_filters::Synchronizer<StereoSyncPolicy>>(
            StereoSyncPolicy(static_cast<std::uint32_t>(queue_depth) * 2U), left_sub_, right_sub_);
        sync_->registerCallback(std::bind(&RelocalizationNode::StereoCallback, this,
            std::placeholders::_1, std::placeholders::_2));

        PublishStatus("WAITING: no query yet");
        RCLCPP_INFO(get_logger(),
            "Relocalization ready: map=%s frame=%s image=%dx%d left=%s right=%s pose=%s "
            "descriptors=%s cosplace_top_k=%u intervals startup=%.2fs reference=%.2fs "
            "recovery=%.2fs after %.1fs",
            map_directory_.c_str(), map_frame_.c_str(), width_, height_, left_topic.c_str(),
            right_topic.c_str(), pose_topic.c_str(),
            options.place.enabled() ? "CosPlace+ALIKED" : "native", options.place.top_k,
            query_interval, reference_interval, recovery_interval, recovery_after);
    }

    ~RelocalizationNode() override
    {
        sync_.reset();
        // Destruction waits for an accepted query and its completion callback.
        session_.reset();
        ShutdownMpp();
    }

private:
    void InitializeMpp()
    {
        // Allow up to five seconds per stage for MPP startup.
        const auto init_with_retry = [](S32 (*initialize)())
        {
            S32 result = -1;
            for (int attempt = 0; attempt < 50 && result != 0; ++attempt)
            {
                result = initialize();
                if (result != 0)
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            return result;
        };
        if (const S32 result = init_with_retry(SYS_Init); result != 0)
            throw std::runtime_error(
                "SYS_Init failed for relocalization: " + std::to_string(result));
        sys_initialized_ = true;
        if (const S32 result = init_with_retry(VB_Init); result != 0)
        {
            ShutdownMpp();
            throw std::runtime_error(
                "VB_Init failed for relocalization: " + std::to_string(result));
        }
        vb_initialized_ = true;
    }

    void ShutdownMpp() noexcept
    {
        if (vb_initialized_)
            (void)VB_Exit();
        if (sys_initialized_)
            (void)SYS_Exit();
        vb_initialized_ = sys_initialized_ = false;
    }

    void PublishStatus(const std::string& text)
    {
        std_msgs::msg::String message;
        message.data = text;
        status_pub_->publish(message);
    }

    void StereoCallback(const Frame::ConstSharedPtr left, const Frame::ConstSharedPtr right)
    {
        const auto now = QuerySchedule::Clock::now();
        const bool localized = navigation_localized_.load();
        bool recovering = false;
        {
            std::lock_guard<std::mutex> lock(schedule_mutex_);
            if (busy_.load() || !schedule_->IsDue(now, localized))
                return;
            recovering = schedule_->IsRecovering(now, localized);
        }
        if (static_cast<int>(left->width) != width_ || static_cast<int>(left->height) != height_ ||
            static_cast<int>(right->width) != width_ || static_cast<int>(right->height) != height_)
        {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                "Camera frame %ux%u does not match the calibrated image %dx%d", left->width,
                left->height, width_, height_);
            return;
        }
        if (recovering != recovering_)
        {
            recovering_ = recovering;
            RCLCPP_INFO(get_logger(), "Relocalization queries at %s rate",
                recovering ? "recovery" : "reference");
        }
        const std::int64_t timestamp_ns = StampNs(left->header.stamp);
        try
        {
            // The camera recycles its buffers, so both planes are copied before
            // the query leaves this callback.
            std::vector<std::uint8_t> left_pixels, right_pixels;
            {
                const ImportedBuffer left_buffer(left->token, audit_, get_logger());
                const ImportedBuffer right_buffer(right->token, audit_, get_logger());
                left_pixels = left_buffer.CopyY(*left);
                right_pixels = right_buffer.CopyY(*right);
            }
            std::vector<localization::InputImage> images(2);
            for (std::uint32_t eye = 0; eye < 2U; ++eye)
            {
                images[eye].pixels = eye ? right_pixels.data() : left_pixels.data();
                images[eye].width = width_;
                images[eye].height = height_;
                images[eye].pitch = width_;
                images[eye].timestamp_ns = timestamp_ns;
                images[eye].camera_index = eye;
            }
            // The SDK searches the saved map without a pose prior in either mode.
            localization::RelocalizationRequest request;
            request.map.location = map_directory_;
            request.observation = session_->CaptureObservation(images);
            const auto begin = QuerySchedule::Clock::now();
            busy_.store(true);
            {
                std::lock_guard<std::mutex> lock(schedule_mutex_);
                schedule_->MarkStarted(now);
            }
            try
            {
                session_->Relocalize(request,
                    [this, begin, timestamp_ns](localization::LocalizationOutcome outcome)
                    { Complete(std::move(outcome), timestamp_ns, begin); });
            }
            catch (...)
            {
                busy_.store(false);
                throw;
            }
        }
        catch (const std::exception& error)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "Relocalization query rejected: %s", error.what());
        }
    }

    // Runs on the library's worker; it must not reenter the session.
    void Complete(localization::LocalizationOutcome outcome, std::int64_t timestamp_ns,
        QuerySchedule::Clock::time_point begin)
    {
        const auto now = QuerySchedule::Clock::now();
        const double elapsed_ms = std::chrono::duration<double, std::milli>(now - begin).count();
        const bool matched = outcome.status == localization::OperationStatus::kSucceeded &&
            outcome.map_from_body && outcome.source_timestamp_ns == timestamp_ns;
        ++queries_;
        if (matched)
        {
            ++matches_;
            // The rig body is the physical left camera, see rig_calibration.h.
            const auto& pose = *outcome.map_from_body;
            nav_msgs::msg::Odometry message;
            message.header.stamp = rclcpp::Time(timestamp_ns);
            message.header.frame_id = map_frame_;
            message.child_frame_id = camera_frame_;
            message.pose.pose.position.x = pose.translation_m[0];
            message.pose.pose.position.y = pose.translation_m[1];
            message.pose.pose.position.z = pose.translation_m[2];
            message.pose.pose.orientation.x = pose.orientation_xyzw[0];
            message.pose.pose.orientation.y = pose.orientation_xyzw[1];
            message.pose.pose.orientation.z = pose.orientation_xyzw[2];
            message.pose.pose.orientation.w = pose.orientation_xyzw[3];
            pose_pub_->publish(message);
            std::lock_guard<std::mutex> lock(schedule_mutex_);
            schedule_->Matched(now);
        }
        std::string detail = std::string(matched ? "MATCHED" : StatusName(outcome.status)) +
            ": timestamp_ns=" + std::to_string(timestamp_ns) +
            " ms=" + std::to_string(static_cast<int>(elapsed_ms)) +
            " matched=" + std::to_string(matches_) + "/" + std::to_string(queries_);
        if (!matched && !outcome.error.empty())
            detail += " error=" + outcome.error;
        PublishStatus(detail);
        if (matched)
            RCLCPP_INFO(get_logger(), "%s", detail.c_str());
        else
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "%s", detail.c_str());
        busy_.store(false);
    }

    std::string map_directory_;
    std::string map_frame_;
    std::string camera_frame_;
    int width_{0};
    int height_{0};
    std::unique_ptr<QuerySchedule> schedule_;
    std::mutex schedule_mutex_;
    std::atomic<bool> busy_{false};
    std::atomic<bool> navigation_localized_{false};
    bool recovering_{false};
    std::uint64_t queries_{0U};
    std::uint64_t matches_{0U};
    bool sys_initialized_{false};
    bool vb_initialized_{false};
    std::shared_ptr<DmaImportAudit> audit_{std::make_shared<DmaImportAudit>()};
    std::unique_ptr<localization::Session> session_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pose_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr navigation_state_sub_;
    message_filters::Subscriber<Frame> left_sub_;
    message_filters::Subscriber<Frame> right_sub_;
    std::unique_ptr<message_filters::Synchronizer<StereoSyncPolicy>> sync_;
};

}  // namespace vio

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    try
    {
        rclcpp::spin(std::make_shared<vio::RelocalizationNode>());
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("relocalization"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
