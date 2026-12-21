// Align visual odometry and depth for navigation and publish map corrections.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/sys_api.h>
#include <sys/vb_api.h>
#include <sys/vb_type.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <common/msg/dma_depth_frame_desc.hpp>

#include "navigation_bridge/depth_sampling.h"
#include "navigation_bridge/localized_map_contract.h"
#include "navigation_bridge/map_alignment.h"
#include "navigation_bridge/navigation_tf_contract.h"
#include "navigation_bridge/navigation_shm.h"
#include "navigation_bridge/pending_depth_expiry.h"
#include "navigation_bridge/rigid_transform.h"

namespace navigation_bridge
{
namespace
{

using DepthMessage = common::msg::DmaDepthFrameDesc;
using Odometry = nav_msgs::msg::Odometry;
using Vector3Stamped = geometry_msgs::msg::Vector3Stamped;

constexpr std::uint32_t kDepthEncodingFloat32Meters = 1U;

std::int64_t StampNs(const builtin_interfaces::msg::Time& stamp)
{
    return static_cast<std::int64_t>(stamp.sec) * 1000000000LL +
        static_cast<std::int64_t>(stamp.nanosec);
}

std::array<double, 9> QuaternionToRotation(double x, double y, double z, double w)
{
    const double norm = std::sqrt(x * x + y * y + z * z + w * w);
    if (!(norm > 1.0e-12) || !std::isfinite(norm))
    {
        throw std::runtime_error("invalid pose quaternion");
    }
    x /= norm;
    y /= norm;
    z /= norm;
    w /= norm;
    return {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
        2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
        2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)};
}

std::array<double, 4> RotationToQuaternion(const std::array<double, 9>& r)
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;
    const double trace = r[0] + r[4] + r[8];
    if (trace > 0.0)
    {
        const double s = std::sqrt(trace + 1.0) * 2.0;
        w = 0.25 * s;
        x = (r[7] - r[5]) / s;
        y = (r[2] - r[6]) / s;
        z = (r[3] - r[1]) / s;
    }
    else if (r[0] > r[4] && r[0] > r[8])
    {
        const double s = std::sqrt(1.0 + r[0] - r[4] - r[8]) * 2.0;
        w = (r[7] - r[5]) / s;
        x = 0.25 * s;
        y = (r[1] + r[3]) / s;
        z = (r[2] + r[6]) / s;
    }
    else if (r[4] > r[8])
    {
        const double s = std::sqrt(1.0 + r[4] - r[0] - r[8]) * 2.0;
        w = (r[2] - r[6]) / s;
        x = (r[1] + r[3]) / s;
        y = 0.25 * s;
        z = (r[5] + r[7]) / s;
    }
    else
    {
        const double s = std::sqrt(1.0 + r[8] - r[0] - r[4]) * 2.0;
        w = (r[3] - r[1]) / s;
        x = (r[2] + r[6]) / s;
        y = (r[5] + r[7]) / s;
        z = 0.25 * s;
    }
    const double norm = std::sqrt(x * x + y * y + z * z + w * w);
    return {x / norm, y / norm, z / norm, w / norm};
}

std::array<double, 3> RotateVector(
    const std::array<double, 9>& rotation, const std::array<double, 3>& vector)
{
    return {rotation[0] * vector[0] + rotation[1] * vector[1] + rotation[2] * vector[2],
        rotation[3] * vector[0] + rotation[4] * vector[1] + rotation[5] * vector[2],
        rotation[6] * vector[0] + rotation[7] * vector[1] + rotation[8] * vector[2]};
}

double VectorNorm(const std::array<double, 3>& vector)
{
    return std::sqrt(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
}

std::array<double, 3> NormalizedVector(const std::array<double, 3>& vector)
{
    const double norm = VectorNorm(vector);
    if (!(norm > 1.0e-12) || !std::isfinite(norm))
    {
        throw std::runtime_error("invalid vector norm");
    }
    return {vector[0] / norm, vector[1] / norm, vector[2] / norm};
}

double DotProduct(const std::array<double, 3>& left, const std::array<double, 3>& right)
{
    return left[0] * right[0] + left[1] * right[1] + left[2] * right[2];
}

std::array<double, 3> CrossProduct(
    const std::array<double, 3>& left, const std::array<double, 3>& right)
{
    return {left[1] * right[2] - left[2] * right[1], left[2] * right[0] - left[0] * right[2],
        left[0] * right[1] - left[1] * right[0]};
}

std::array<double, 9> RotationBetweenVectors(
    const std::array<double, 3>& from, const std::array<double, 3>& to)
{
    const auto source = NormalizedVector(from);
    const auto target = NormalizedVector(to);
    const double cosine = std::clamp(DotProduct(source, target), -1.0, 1.0);
    if (cosine > 1.0 - 1.0e-12)
    {
        return {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    }
    if (cosine < -1.0 + 1.0e-12)
    {
        const std::array<double, 3> reference = std::abs(source[0]) < std::abs(source[1])
            ? std::array<double, 3>{1.0, 0.0, 0.0}
            : std::array<double, 3>{0.0, 1.0, 0.0};
        const auto axis = NormalizedVector(CrossProduct(source, reference));
        return {2.0 * axis[0] * axis[0] - 1.0, 2.0 * axis[0] * axis[1], 2.0 * axis[0] * axis[2],
            2.0 * axis[1] * axis[0], 2.0 * axis[1] * axis[1] - 1.0, 2.0 * axis[1] * axis[2],
            2.0 * axis[2] * axis[0], 2.0 * axis[2] * axis[1], 2.0 * axis[2] * axis[2] - 1.0};
    }

    const auto cross = CrossProduct(source, target);
    const double scale = (1.0 - cosine) / DotProduct(cross, cross);
    const std::array<double, 9> cross_matrix{
        0.0, -cross[2], cross[1], cross[2], 0.0, -cross[0], -cross[1], cross[0], 0.0};
    std::array<double, 9> cross_squared{};
    for (int row = 0; row < 3; ++row)
    {
        for (int column = 0; column < 3; ++column)
        {
            for (int inner = 0; inner < 3; ++inner)
            {
                cross_squared[static_cast<std::size_t>(row * 3 + column)] +=
                    cross_matrix[static_cast<std::size_t>(row * 3 + inner)] *
                    cross_matrix[static_cast<std::size_t>(inner * 3 + column)];
            }
        }
    }
    std::array<double, 9> rotation{};
    for (std::size_t index = 0; index < rotation.size(); ++index)
    {
        rotation[index] =
            (index % 4U == 0U ? 1.0 : 0.0) + cross_matrix[index] + scale * cross_squared[index];
    }
    return rotation;
}

Transform TransformFromOdometry(const Odometry& message)
{
    Transform result;
    const auto& pose = message.pose.pose;
    result.rotation = QuaternionToRotation(
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
    result.translation = {pose.position.x, pose.position.y, pose.position.z};
    for (double value : result.translation)
        if (!std::isfinite(value))
            throw std::runtime_error("pose translation must be finite");
    return result;
}

Transform TransformFromDepth(const DepthMessage& message)
{
    ValidateMapTransform(
        std::vector<double>(message.left_from_depth.begin(), message.left_from_depth.end()));
    Transform result;
    for (int row = 0; row < 3; ++row)
    {
        for (int column = 0; column < 3; ++column)
        {
            result.rotation[static_cast<std::size_t>(row * 3 + column)] =
                message.left_from_depth[static_cast<std::size_t>(row * 4 + column)];
        }
        result.translation[static_cast<std::size_t>(row)] =
            message.left_from_depth[static_cast<std::size_t>(row * 4 + 3)];
    }
    return result;
}

void SetPose(Odometry& message, const Transform& transform)
{
    message.pose.pose.position.x = transform.translation[0];
    message.pose.pose.position.y = transform.translation[1];
    message.pose.pose.position.z = transform.translation[2];
    const auto quaternion = RotationToQuaternion(transform.rotation);
    message.pose.pose.orientation.x = quaternion[0];
    message.pose.pose.orientation.y = quaternion[1];
    message.pose.pose.orientation.z = quaternion[2];
    message.pose.pose.orientation.w = quaternion[3];
}

uav_navigation_shm::PoseRecord MakePoseRecord(const Odometry& message)
{
    uav_navigation_shm::PoseRecord output;
    output.stamp_ns = StampNs(message.header.stamp);
    output.position[0] = message.pose.pose.position.x;
    output.position[1] = message.pose.pose.position.y;
    output.position[2] = message.pose.pose.position.z;
    output.orientation_xyzw[0] = message.pose.pose.orientation.x;
    output.orientation_xyzw[1] = message.pose.pose.orientation.y;
    output.orientation_xyzw[2] = message.pose.pose.orientation.z;
    output.orientation_xyzw[3] = message.pose.pose.orientation.w;
    return output;
}

class ImportedBuffer
{
public:
    explicit ImportedBuffer(std::uint64_t token)
    {
        if (token == 0U || VB_Import(token, &handle_) != 0 || handle_ == 0U)
        {
            throw std::runtime_error("VB_Import failed for navigation depth");
        }
        if (VB_GetDmaBufFd(handle_, &fd_) != 0 || fd_ < 0 ||
            VB_GetVirAddr(handle_, &address_) != 0 || address_ == nullptr)
        {
            (void)VB_ReleaseBuffer(handle_);
            handle_ = 0U;
            throw std::runtime_error("VB_GetVirAddr failed for navigation depth");
        }
        struct stat info{};
        if (fstat(fd_, &info) != 0 || info.st_size <= 0)
        {
            (void)VB_ReleaseBuffer(handle_);
            handle_ = 0U;
            throw std::runtime_error("cannot determine navigation depth allocation size");
        }
        size_ = static_cast<std::uint64_t>(info.st_size);
    }

    ~ImportedBuffer()
    {
        if (handle_ != 0U)
        {
            (void)VB_ReleaseBuffer(handle_);
        }
    }

    ImportedBuffer(const ImportedBuffer&) = delete;
    ImportedBuffer& operator=(const ImportedBuffer&) = delete;

    int Fd() const { return fd_; }

    std::uint64_t Size() const { return size_; }

    const std::uint8_t* Data() const { return static_cast<const std::uint8_t*>(address_); }

private:
    UL handle_{0U};
    S32 fd_{-1};
    std::uint64_t size_{0U};
    void* address_{nullptr};
};

class CpuRead
{
public:
    explicit CpuRead(int fd) : fd_(fd)
    {
        dma_buf_sync sync{};
        sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
        if (ioctl(fd_, DMA_BUF_IOCTL_SYNC, &sync) != 0)
            throw std::runtime_error("navigation depth READ START cache sync failed");
    }

    ~CpuRead()
    {
        if (!finished_)
            (void)End();
    }

    void Finish()
    {
        finished_ = true;
        if (End() != 0)
            throw std::runtime_error("navigation depth READ END cache sync failed");
    }

    CpuRead(const CpuRead&) = delete;

private:
    int End() const
    {
        dma_buf_sync sync{};
        sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
        return ioctl(fd_, DMA_BUF_IOCTL_SYNC, &sync);
    }

    int fd_;
    bool finished_{false};
};

struct PoseInput
{
    Odometry::ConstSharedPtr message;
    LocalizedMapGate::Clock::time_point received;
    std::uint64_t generation;
};

struct DepthInput
{
    DepthMessage::ConstSharedPtr message;
    std::shared_ptr<ImportedBuffer> imported;
    LocalizedMapGate::Clock::time_point received;
};

struct Pair
{
    PoseInput pose;
    DepthInput depth;
};

}  // namespace

class NavigationBridgeNode final : public rclcpp::Node
{
public:
    NavigationBridgeNode() : rclcpp::Node("navigation_bridge")
    {
        const auto pose_mode = declare_parameter<std::string>("pose_mode", "local_vio");
        if (pose_mode != "local_vio" && pose_mode != "localized_map")
            throw std::runtime_error("pose_mode must be local_vio or localized_map");
        localized_map_mode_ = pose_mode == "localized_map";
        enable_map_alignment_ = declare_parameter<bool>("enable_map_alignment", false);
        if (localized_map_mode_ && enable_map_alignment_)
            throw std::runtime_error("enable_map_alignment requires pose_mode=local_vio");
        const auto map_alignment_source =
            declare_parameter<std::string>("map_alignment_source", "native");
        if (map_alignment_source != "native" && map_alignment_source != "external")
            throw std::runtime_error("map_alignment_source must be native or external");
        const bool external_map_alignment = map_alignment_source == "external";
        if (external_map_alignment && !enable_map_alignment_)
            throw std::runtime_error("external map alignment requires enable_map_alignment");
        const bool keep_pose_during_relocalization =
            declare_parameter<bool>("keep_pose_during_relocalization", false);
        if (keep_pose_during_relocalization && !enable_map_alignment_)
            throw std::runtime_error("Retained navigation poses require map alignment");
        map_frame_ = declare_parameter<std::string>("map_frame", "map");
        native_map_frame_ = declare_parameter<std::string>("native_map_frame", "native_map");
        const auto global_map_pose_topic =
            declare_parameter<std::string>("global_map_pose_topic", "/slam/pose/image");
        const auto map_to_odom_topic =
            declare_parameter<std::string>("map_to_odom_topic", "/navigation/map_to_odom");
        const auto localization_state_topic = declare_parameter<std::string>(
            "localization_state_topic", "/navigation/localization_state");
        // Body pose in the map frame for map-frame planners. Empty disables it.
        const auto map_odom_topic = declare_parameter<std::string>("map_odom_topic", "");
        if (!map_odom_topic.empty() && !enable_map_alignment_)
            throw std::runtime_error("map_odom_topic requires map alignment");
        const auto map_alignment_capacity =
            declare_parameter<int>("map_alignment_history_capacity", 256);
        const auto map_alignment_age = declare_parameter<int>("map_alignment_maximum_age_ms", 500);
        const auto map_alignment_pair_age =
            declare_parameter<int>("map_alignment_maximum_pair_age_ms", 0);
        const auto map_alignment_jump_translation =
            declare_parameter<double>("map_alignment_jump_translation_m", 0.0);
        const auto map_alignment_jump_rotation =
            declare_parameter<double>("map_alignment_jump_rotation_deg", 0.0);
        const auto local_tracking_mode_topic =
            declare_parameter<std::string>("local_tracking_mode_topic", "/vio/tracking_mode");
        slam_status_topic_ =
            declare_parameter<std::string>("slam_status_topic", "/localization/slam_status");
        maximum_pair_age_ms_ = declare_parameter<int>("maximum_pair_age_ms", 500);
        // Heartbeat of the stamped state and map-to-odom pair; 0 publishes the
        // pair at every image event. A change is always published at once.
        const auto alignment_topic_hz = declare_parameter<double>("map_alignment_topic_hz", 5.0);
        if (!std::isfinite(alignment_topic_hz) || alignment_topic_hz < 0.0)
            throw std::invalid_argument("map_alignment_topic_hz must be finite and non-negative");
        map_alignment_topic_period_ = alignment_topic_hz > 0.0
            ? std::chrono::duration_cast<MapAlignment::Clock::duration>(
                    std::chrono::duration<double>(1.0 / alignment_topic_hz))
            : MapAlignment::Clock::duration::zero();
        const auto map_transform = declare_parameter<std::vector<double>>(
            "map_from_native_map_row_major16", std::vector<double>{});
        if (localized_map_mode_ || enable_map_alignment_)
        {
            ValidateMapTransform(map_transform);
            for (std::size_t row = 0U; row < 3U; ++row)
            {
                for (std::size_t column = 0U; column < 3U; ++column)
                    map_from_native_map_.rotation[3U * row + column] =
                        map_transform[4U * row + column];
                map_from_native_map_.translation[row] = map_transform[4U * row + 3U];
            }
        }
        image_pose_topic_ = declare_parameter<std::string>(
            "image_pose_topic", localized_map_mode_ ? "/slam/pose/image" : "/vio/pose/image");
        depth_topic_ = declare_parameter<std::string>("depth_topic", "/las2/depth_desc");
        gravity_topic_ = declare_parameter<std::string>("gravity_topic", "/vio/gravity");
        shm_name_ = declare_parameter<std::string>("shm_name", uav_navigation_shm::kDefaultName);
        world_frame_ = declare_parameter<std::string>(
            "world_frame", localized_map_mode_ ? "map_ros_gravity" : "world");
        vio_world_frame_ = declare_parameter<std::string>("vio_world_frame", "vio_world");
        base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
        depth_frame_ = declare_parameter<std::string>("depth_frame", "depth_camera_frame");
        left_camera_frame_ = declare_parameter<std::string>("left_camera_frame", "");
        const auto vio_rig_frame = declare_parameter<std::string>("vio_rig_frame", "camera_rig");
        if (enable_map_alignment_)
        {
            ValidateLeftCameraFrame(left_camera_frame_,
                {map_frame_, native_map_frame_, world_frame_, base_frame_, depth_frame_,
                    vio_world_frame_, vio_rig_frame});
            if (map_alignment_capacity < 1 || map_alignment_capacity > 65536 ||
                map_alignment_age < 1 || map_alignment_age > 60000 || map_alignment_pair_age < 0 ||
                map_alignment_pair_age > 60000 || native_map_frame_.empty() ||
                global_map_pose_topic.empty() || map_to_odom_topic.empty() ||
                (external_map_alignment && local_tracking_mode_topic.empty()) ||
                localization_state_topic.empty() || map_frame_ == world_frame_ ||
                map_frame_ == base_frame_ || map_frame_ == depth_frame_ ||
                map_frame_ == vio_world_frame_ || world_frame_ == vio_world_frame_ ||
                base_frame_ == vio_world_frame_ || depth_frame_ == vio_world_frame_)
                throw std::runtime_error("invalid map alignment frames, topics or limits");
            map_alignment_ =
                std::make_unique<MapAlignment>(static_cast<std::size_t>(map_alignment_capacity),
                    std::chrono::milliseconds(map_alignment_age),
                    std::chrono::milliseconds(map_alignment_pair_age),
                    external_map_alignment ? MapAlignment::Source::kExternal
                                            : MapAlignment::Source::kNative,
                    keep_pose_during_relocalization);
            if (!std::isfinite(map_alignment_jump_translation) ||
                !std::isfinite(map_alignment_jump_rotation) ||
                map_alignment_jump_translation < 0.0 || map_alignment_jump_rotation < 0.0 ||
                map_alignment_jump_rotation > 180.0)
                throw std::runtime_error("invalid map alignment jump limits");
            if (map_alignment_jump_translation > 0.0 || map_alignment_jump_rotation > 0.0)
            {
                // The native source already reports pose jumps through its status.
                if (!external_map_alignment)
                    throw std::runtime_error(
                        "map alignment jump limits require the external source");
                map_alignment_->EnableLocalJumpDetection(map_alignment_jump_translation,
                    map_alignment_jump_rotation * std::acos(-1.0) / 180.0);
            }
        }
        sensor_tf_from_base_ = declare_parameter<bool>("sensor_tf_from_base", false);
        const auto ready_topic = declare_parameter<std::string>("ready_topic", "");
        queue_depth_ = declare_parameter<int>("queue_depth", 2);
        pair_buffer_depth_ = declare_parameter<int>("pair_buffer_depth", 16);
        const auto depth_sampling_mode =
            declare_parameter<std::string>("depth_sampling_mode", "adaptive_edges");
        if (depth_sampling_mode != "fixed" && depth_sampling_mode != "adaptive_edges")
        {
            throw std::runtime_error("depth_sampling_mode must be fixed or adaptive_edges");
        }
        depth_sampling_.adaptive_edges = depth_sampling_mode == "adaptive_edges";
        depth_sampling_.skip_pixel =
            declare_parameter<int>("skip_pixel", depth_sampling_.skip_pixel);
        depth_sampling_.minimum_depth_m =
            declare_parameter<double>("min_depth_m", depth_sampling_.minimum_depth_m);
        depth_sampling_.maximum_depth_m =
            declare_parameter<double>("max_depth_m", depth_sampling_.maximum_depth_m);
        depth_sampling_.maximum_ray_length_m =
            declare_parameter<double>("max_ray_length_m", depth_sampling_.maximum_ray_length_m);
        depth_sampling_.emit_clear_rays =
            declare_parameter<bool>("emit_clear_rays", depth_sampling_.emit_clear_rays);
        depth_sampling_.depth_jump_absolute_m = declare_parameter<double>(
            "adaptive_depth_jump_absolute_m", depth_sampling_.depth_jump_absolute_m);
        depth_sampling_.depth_jump_relative = declare_parameter<double>(
            "adaptive_depth_jump_relative", depth_sampling_.depth_jump_relative);
        depth_sampling_.reject_flying_pixels = declare_parameter<bool>(
            "depth_flying_pixel_filter_enabled", depth_sampling_.reject_flying_pixels);
        depth_sampling_.flying_pixel_depth_tolerance_m = declare_parameter<double>(
            "depth_flying_pixel_absolute_m", depth_sampling_.flying_pixel_depth_tolerance_m);
        depth_sampling_.flying_pixel_depth_tolerance_relative = declare_parameter<double>(
            "depth_flying_pixel_relative", depth_sampling_.flying_pixel_depth_tolerance_relative);
        cloud_publish_hz_ = declare_parameter<double>("cloud_publish_hz", 0.0);
        publish_tf_ = declare_parameter<bool>("publish_tf", true);
        gravity_alignment_enabled_ = declare_parameter<bool>("gravity_alignment_enabled", true);
        gravity_alignment_samples_ = declare_parameter<int>("gravity_alignment_samples", 30);
        gravity_min_norm_m_s2_ = declare_parameter<double>("gravity_min_norm_m_s2", 7.0);
        gravity_max_norm_m_s2_ = declare_parameter<double>("gravity_max_norm_m_s2", 12.5);
        gravity_max_deviation_deg_ = declare_parameter<double>("gravity_max_deviation_deg", 5.0);

        const auto base_from_left_translation =
            declare_parameter<std::vector<double>>("base_from_left.translation", {0.0, 0.0, 0.0});
        const auto base_from_left_quaternion = declare_parameter<std::vector<double>>(
            "base_from_left.quaternion_xyzw", {-0.5, 0.5, -0.5, 0.5});
        if (queue_depth_ < 1 || pair_buffer_depth_ < 2 || shm_name_.empty() ||
            shm_name_.front() != '/' || !IsValidDepthSamplingOptions(depth_sampling_) ||
            base_from_left_translation.size() != 3U || base_from_left_quaternion.size() != 4U ||
            gravity_alignment_samples_ < 1 || !(gravity_min_norm_m_s2_ > 0.0) ||
            !(gravity_max_norm_m_s2_ > gravity_min_norm_m_s2_) ||
            !(gravity_max_deviation_deg_ > 0.0 && gravity_max_deviation_deg_ < 90.0) ||
            gravity_topic_.empty() || vio_world_frame_.empty() || world_frame_.empty() ||
            map_frame_.empty() || slam_status_topic_.empty() || maximum_pair_age_ms_ <= 0 ||
            !std::isfinite(cloud_publish_hz_) || cloud_publish_hz_ < 0.0 ||
            cloud_publish_hz_ > 1000.0 ||
            (sensor_tf_from_base_ &&
                (base_frame_.empty() || depth_frame_.empty() || world_frame_ == base_frame_ ||
                    world_frame_ == depth_frame_ || base_frame_ == depth_frame_)))
        {
            throw std::runtime_error("invalid navigation_bridge parameters");
        }
        base_from_left_.translation = {base_from_left_translation[0], base_from_left_translation[1],
            base_from_left_translation[2]};
        for (double value : base_from_left_.translation)
            if (!std::isfinite(value))
                throw std::runtime_error("base_from_left translation must be finite");
        base_from_left_.rotation =
            QuaternionToRotation(base_from_left_quaternion[0], base_from_left_quaternion[1],
                base_from_left_quaternion[2], base_from_left_quaternion[3]);
        left_from_base_ = Inverse(base_from_left_);
        // The navigation world differs from the raw VIO world by rotation only.
        // Keep the physical camera mounting translation exclusively in
        // left_from_base_ rather than shifting the world origin.
        unaligned_world_from_vio_world_.rotation = base_from_left_.rotation;
        unaligned_world_from_vio_world_.translation = {0.0, 0.0, 0.0};
        if (localized_map_mode_ || !gravity_alignment_enabled_)
        {
            gravity_alignment_ready_ = true;
        }

        shm_writer_ = std::make_unique<uav_navigation_shm::Writer>(shm_name_);
        if (publish_tf_)
        {
            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
            if (enable_map_alignment_)
                static_tf_broadcaster_ =
                    std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
        }

        if (SYS_Init() != 0)
        {
            throw std::runtime_error("SYS_Init failed for navigation bridge");
        }
        sys_initialized_ = true;
        if (VB_Init() != 0)
        {
            (void)SYS_Exit();
            sys_initialized_ = false;
            throw std::runtime_error("VB_Init failed for navigation bridge");
        }
        vb_initialized_ = true;

        image_pose_sub_ = create_subscription<Odometry>(image_pose_topic_,
            rclcpp::SensorDataQoS().keep_last(queue_depth_),
            std::bind(&NavigationBridgeNode::ImagePoseCallback, this, std::placeholders::_1));
        depth_sub_ = create_subscription<DepthMessage>(depth_topic_,
            rclcpp::SensorDataQoS().keep_last(queue_depth_),
            std::bind(&NavigationBridgeNode::DepthCallback, this, std::placeholders::_1));
        if (localized_map_mode_ || (enable_map_alignment_ && !external_map_alignment))
        {
            slam_status_sub_ = create_subscription<std_msgs::msg::String>(slam_status_topic_,
                rclcpp::QoS(1).reliable().transient_local(),
                std::bind(&NavigationBridgeNode::SlamStatusCallback, this, std::placeholders::_1));
        }
        if (!localized_map_mode_)
        {
            gravity_sub_ = create_subscription<Vector3Stamped>(gravity_topic_,
                rclcpp::SensorDataQoS().keep_last(queue_depth_),
                std::bind(&NavigationBridgeNode::GravityCallback, this, std::placeholders::_1));
        }
        if (enable_map_alignment_)
        {
            global_map_pose_sub_ = create_subscription<Odometry>(global_map_pose_topic,
                rclcpp::SensorDataQoS().keep_last(queue_depth_),
                std::bind(
                    &NavigationBridgeNode::GlobalMapPoseCallback, this, std::placeholders::_1));
            map_to_odom_pub_ = create_publisher<geometry_msgs::msg::TransformStamped>(
                map_to_odom_topic, rclcpp::QoS(1).reliable().transient_local());
            localization_state_pub_ = create_publisher<std_msgs::msg::String>(
                localization_state_topic, rclcpp::QoS(1).reliable().transient_local());
            if (!map_odom_topic.empty())
                map_odom_pub_ = create_publisher<Odometry>(map_odom_topic, rclcpp::SensorDataQoS());
            if (external_map_alignment)
            {
                local_tracking_mode_sub_ = create_subscription<std_msgs::msg::String>(
                    local_tracking_mode_topic, rclcpp::SensorDataQoS(),
                    [this](std_msgs::msg::String::ConstSharedPtr message)
                    {
                        std::lock_guard<std::mutex> lock(pair_mutex_);
                        if (map_alignment_->UpdateLocalTrackingMode(message->data))
                        {
                            PublishLocalizationState(MapAlignment::Clock::now());
                            // LOST suppresses image poses, so revoke the last
                            // map pose here even if tracking never resumes.
                            InvalidateMapOdometry();
                        }
                    });
            }
            PublishLocalizationState(MapAlignment::Clock::now());
        }
        if (!ready_topic.empty())
        {
            ready_pub_ = create_publisher<std_msgs::msg::Bool>(
                ready_topic, rclcpp::QoS(1).reliable().transient_local());
        }
        worker_ = std::thread(&NavigationBridgeNode::WorkerLoop, this);

        // Readiness certifies this writer's complete initialization, not native
        // localization. A subscriber may join after this one-shot event.
        if (ready_pub_)
        {
            std_msgs::msg::Bool ready;
            ready.data = true;
            ready_pub_->publish(ready);
        }

        RCLCPP_INFO(get_logger(),
            "navigation bridge ready: mode=%s world=%s pose=%s depth=%s gravity=%s -> POSIX SHM=%s "
            "sampling=%s skip=%d max_depth=%.2fm cloud_hz=%.1f capacity=%u gravity_align=%s "
            "flying_pixel_filter=%s",
            pose_mode.c_str(), world_frame_.c_str(), image_pose_topic_.c_str(),
            depth_topic_.c_str(), gravity_topic_.c_str(), shm_name_.c_str(),
            depth_sampling_mode.c_str(), depth_sampling_.skip_pixel,
            depth_sampling_.maximum_depth_m, cloud_publish_hz_, uav_navigation_shm::kMaxPoints,
            localized_map_mode_ ? "saved_map_transform"
                                : (gravity_alignment_enabled_ ? "enabled" : "disabled"),
            depth_sampling_.reject_flying_pixels ? "enabled" : "disabled");
    }

    ~NavigationBridgeNode() override
    {
        stopping_.store(true);
        pair_cv_.notify_all();
        if (worker_.joinable())
        {
            worker_.join();
        }
        {
            std::lock_guard<std::mutex> lock(pair_mutex_);
            pairs_.clear();
            depths_.clear();
            image_poses_.clear();
        }
        shm_writer_.reset();
        if (vb_initialized_)
        {
            (void)VB_Exit();
        }
        if (sys_initialized_)
        {
            (void)SYS_Exit();
        }
    }

private:
    std::optional<Transform> GravityAlignment() const
    {
        std::lock_guard<std::mutex> lock(gravity_mutex_);
        if (!gravity_alignment_ready_)
        {
            return std::nullopt;
        }
        return gravity_aligned_world_from_unaligned_world_;
    }

    bool IsGravityAlignmentReady() const
    {
        std::lock_guard<std::mutex> lock(gravity_mutex_);
        return gravity_alignment_ready_;
    }

    Odometry TransformBodyOdometry(const Odometry& input) const
    {
        const auto alignment = GravityAlignment();
        if (!alignment)
        {
            throw std::runtime_error("gravity alignment is not initialized");
        }
        Odometry output = input;
        output.header.frame_id = world_frame_;
        output.child_frame_id = base_frame_;
        // Local VIO receives the optical-to-ROS world basis and live gravity
        // rotation. Saved-map mode already supplies the complete frozen world
        // transform, so no second optical basis or gravity rotation is applied.
        const Transform world_from_vio_world = localized_map_mode_
            ? map_from_native_map_
            : Compose(*alignment, unaligned_world_from_vio_world_);
        SetPose(output,
            Compose(Compose(world_from_vio_world, TransformFromOdometry(input)), left_from_base_));
        return output;
    }

    Odometry MakeSensorOdometry(const Odometry& image_pose, const DepthMessage& depth) const
    {
        const auto alignment = GravityAlignment();
        if (!alignment)
        {
            throw std::runtime_error("gravity alignment is not initialized");
        }
        Odometry output = image_pose;
        output.header = depth.header;
        output.header.frame_id = world_frame_;
        output.child_frame_id = depth_frame_;
        const Transform world_from_vio_world = localized_map_mode_
            ? map_from_native_map_
            : Compose(*alignment, unaligned_world_from_vio_world_);
        SetPose(output,
            Compose(Compose(world_from_vio_world, TransformFromOdometry(image_pose)),
                TransformFromDepth(depth)));
        return output;
    }

    void PublishBody(const Odometry& message)
    {
        if (!IsGravityAlignmentReady())
        {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                "waiting for stable gravity before publishing navigation poses");
            return;
        }
        try
        {
            const Odometry body = TransformBodyOdometry(message);
            shm_writer_->WriteBody(MakePoseRecord(body));
            PublishVioWorldTransform(body.header.stamp);
            PublishTransform(body);
            if (map_alignment_)
            {
                const auto now = MapAlignment::Clock::now();
                // Recover the same local odom-from-left used for SHM. This
                // includes the original latched gravity/basis exactly once.
                const auto odom_from_left = Compose(TransformFromOdometry(body), base_from_left_);
                if (map_alignment_->LocalPose(StampNs(body.header.stamp), odom_from_left, now))
                {
                    PublishMapAlignment(body.header.stamp, now);
                    PublishMapOdometry(body, now);
                }
                if (reported_local_jumps_ != map_alignment_->LocalJumpCount())
                {
                    reported_local_jumps_ = map_alignment_->LocalJumpCount();
                    const auto& jump = map_alignment_->LastLocalJump();
                    RCLCPP_WARN(get_logger(),
                        "VIO pose jump: timestamp_ns=%" PRId64
                        " dt_ms=%.3f translation_m=%.3f rotation_deg=%.2f; map "
                        "alignment is UNLOCALIZED until the next verified map pose",
                        jump.timestamp, static_cast<double>(jump.interval_ns) / 1.0e6,
                        jump.translation_m, jump.rotation_rad * 180.0 / std::acos(-1.0));
                }
            }
        }
        catch (const std::exception& error)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000, "dropping invalid body pose: %s", error.what());
        }
    }

    void PublishTransform(const Odometry& message)
    {
        if (!tf_broadcaster_)
        {
            return;
        }
        const auto& pose = message.pose.pose;
        const double quaternion_norm = std::sqrt(pose.orientation.x * pose.orientation.x +
            pose.orientation.y * pose.orientation.y + pose.orientation.z * pose.orientation.z +
            pose.orientation.w * pose.orientation.w);
        if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
            !std::isfinite(pose.position.z) || !std::isfinite(quaternion_norm) ||
            quaternion_norm <= 1.0e-9)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "invalid navigation transform %s -> %s; TF dropped",
                message.header.frame_id.c_str(), message.child_frame_id.c_str());
            return;
        }
        geometry_msgs::msg::TransformStamped transform;
        transform.header = message.header;
        transform.child_frame_id = message.child_frame_id;
        transform.transform.translation.x = pose.position.x;
        transform.transform.translation.y = pose.position.y;
        transform.transform.translation.z = pose.position.z;
        transform.transform.rotation.x = pose.orientation.x / quaternion_norm;
        transform.transform.rotation.y = pose.orientation.y / quaternion_norm;
        transform.transform.rotation.z = pose.orientation.z / quaternion_norm;
        transform.transform.rotation.w = pose.orientation.w / quaternion_norm;
        tf_broadcaster_->sendTransform(transform);
    }

    void PublishVioWorldTransform(const builtin_interfaces::msg::Time& stamp)
    {
        if (!static_tf_broadcaster_ || vio_world_transform_published_)
            return;
        const auto alignment = GravityAlignment();
        if (!alignment)
            return;
        const auto odom_from_vio_world = Compose(*alignment, unaligned_world_from_vio_world_);
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = stamp;
        transform.header.frame_id = world_frame_;
        transform.child_frame_id = vio_world_frame_;
        const auto quaternion = RotationToQuaternion(odom_from_vio_world.rotation);
        transform.transform.rotation.x = quaternion[0];
        transform.transform.rotation.y = quaternion[1];
        transform.transform.rotation.z = quaternion[2];
        transform.transform.rotation.w = quaternion[3];
        std::vector<geometry_msgs::msg::TransformStamped> transforms{transform};
        if (!left_camera_frame_.empty())
        {
            // This is the measured mounting extrinsic, independent of either
            // the world gravity/basis rotation or a global map correction.
            geometry_msgs::msg::TransformStamped camera;
            camera.header.stamp = stamp;
            camera.header.frame_id = base_frame_;
            camera.child_frame_id = left_camera_frame_;
            camera.transform.translation.x = base_from_left_.translation[0];
            camera.transform.translation.y = base_from_left_.translation[1];
            camera.transform.translation.z = base_from_left_.translation[2];
            const auto mounting = RotationToQuaternion(base_from_left_.rotation);
            camera.transform.rotation.x = mounting[0];
            camera.transform.rotation.y = mounting[1];
            camera.transform.rotation.z = mounting[2];
            camera.transform.rotation.w = mounting[3];
            transforms.push_back(camera);
        }
        static_tf_broadcaster_->sendTransform(transforms);
        vio_world_transform_published_ = true;
    }

    void SlamStatusCallback(const std_msgs::msg::String::ConstSharedPtr message)
    {
        std::lock_guard<std::mutex> lock(pair_mutex_);
        if (map_alignment_)
        {
            map_alignment_->GetStatus(message->data);
            // Native invalidation gates global goals immediately. The local
            // pose/depth queues, gravity lock and SHM writer remain untouched.
            const auto now = MapAlignment::Clock::now();
            if (std::string(map_alignment_->GetState(now)) != "LOCALIZED")
                PublishLocalizationState(now);
            return;
        }
        const auto generation = localization_gate_.Generation();
        localization_gate_.GetStatus(message->data);
        if (generation != localization_gate_.Generation())
        {
            image_poses_.clear();
            depths_.clear();
            pairs_.clear();
        }
        RCLCPP_INFO(get_logger(), "navigation native localization gate: %s", message->data.c_str());
    }

    void GlobalMapPoseCallback(const Odometry::ConstSharedPtr message)
    {
        if (message->header.frame_id != native_map_frame_)
            return;
        try
        {
            const auto map_from_left =
                Compose(map_from_native_map_, TransformFromOdometry(*message));
            std::lock_guard<std::mutex> lock(pair_mutex_);
            map_alignment_->GlobalPose(
                StampNs(message->header.stamp), map_from_left, MapAlignment::Clock::now());
            // TF publication belongs solely to the next local image event.
            // A late SLAM pose must not republish a previously emitted stamp.
        }
        catch (const std::exception& error)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "global map alignment pose rejected: %s", error.what());
        }
    }

    // A non-finite position prevents the global planner from starting new
    // routes at an obsolete pose. Send one marker per loss of valid odometry.
    void InvalidateMapOdometry(std::optional<builtin_interfaces::msg::Time> stamp = std::nullopt)
    {
        if (!last_valid_map_odom_stamp_)
            return;
        Odometry marker;
        marker.header.stamp = stamp.value_or(*last_valid_map_odom_stamp_);
        marker.header.frame_id = map_frame_;
        marker.child_frame_id = base_frame_;
        marker.pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
        map_odom_pub_->publish(marker);
        last_valid_map_odom_stamp_.reset();
    }

    void PublishMapOdometry(const Odometry& body, MapAlignment::Clock::time_point now)
    {
        if (!map_odom_pub_)
            return;
        if (std::string(map_alignment_->GetState(now)) != "LOCALIZED")
        {
            InvalidateMapOdometry(body.header.stamp);
            return;
        }
        Odometry map_body = body;
        map_body.header.frame_id = map_frame_;
        map_body.child_frame_id = base_frame_;
        SetPose(map_body, Compose(map_alignment_->MapFromOdom(), TransformFromOdometry(body)));
        map_odom_pub_->publish(map_body);
        last_valid_map_odom_stamp_ = body.header.stamp;
    }

    void PublishLocalizationState(MapAlignment::Clock::time_point now)
    {
        if (!localization_state_pub_)
            return;
        std_msgs::msg::String message;
        message.data = std::string(map_alignment_->GetState(now)) +
            ": timestamp_ns=" + std::to_string(last_map_alignment_published_stamp_) +
            " generation=" + std::to_string(map_alignment_->Generation());
        localization_state_pub_->publish(message);
    }

    void PublishMapAlignment(
        const builtin_interfaces::msg::Time& stamp, MapAlignment::Clock::time_point now)
    {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = stamp;
        transform.header.frame_id = map_frame_;
        transform.child_frame_id = world_frame_;
        const auto& alignment = map_alignment_->MapFromOdom();
        transform.transform.translation.x = alignment.translation[0];
        transform.transform.translation.y = alignment.translation[1];
        transform.transform.translation.z = alignment.translation[2];
        const auto quaternion = RotationToQuaternion(alignment.rotation);
        transform.transform.rotation.x = quaternion[0];
        transform.transform.rotation.y = quaternion[1];
        transform.transform.rotation.z = quaternion[2];
        transform.transform.rotation.w = quaternion[3];
        if (tf_broadcaster_)
            tf_broadcaster_->sendTransform(transform);
        // TF follows every image event. The topic pair carries the same
        // content between corrections, so it is sent when the state, the
        // generation or the alignment changes and otherwise as a heartbeat.
        const std::string state = map_alignment_->GetState(now);
        const auto generation = map_alignment_->Generation();
        const bool changed = !map_alignment_pair_published_ || state != paired_state_ ||
            generation != paired_generation_ ||
            alignment.translation != paired_alignment_.translation ||
            alignment.rotation != paired_alignment_.rotation;
        // Half an image period of slack keeps the heartbeat on the frame grid.
        if (!changed &&
            now - paired_at_ + std::chrono::milliseconds(8) < map_alignment_topic_period_)
            return;
        map_to_odom_pub_->publish(transform);
        last_map_alignment_published_stamp_ = StampNs(stamp);
        // Subscribers pair this exact stamp with the metadata topic. Only the
        // correction from an accepted image pair can authorize global goals.
        PublishLocalizationState(now);
        map_alignment_pair_published_ = true;
        paired_state_ = state;
        paired_generation_ = generation;
        paired_alignment_ = alignment;
        paired_at_ = now;
    }

    void ImagePoseCallback(const Odometry::ConstSharedPtr message)
    {
        const std::int64_t timestamp = StampNs(message->header.stamp);
        if (timestamp <= 0 ||
            message->header.frame_id != (localized_map_mode_ ? map_frame_ : vio_world_frame_))
            return;
        try
        {
            (void)TransformFromOdometry(*message);
        }
        catch (const std::exception&)
        {
            return;
        }
        std::lock_guard<std::mutex> lock(pair_mutex_);
        if (localized_map_mode_ &&
            !localization_gate_.Admit(timestamp, message->header.frame_id, map_frame_))
            return;
        image_poses_[timestamp] = {
            message, LocalizedMapGate::Clock::now(), localization_gate_.Generation()};
        TryPairLocked(timestamp);
        TrimMapsLocked();
        PublishBody(*message);
    }

    void DepthCallback(const DepthMessage::ConstSharedPtr message)
    {
        const std::int64_t timestamp = StampNs(message->header.stamp);
        if (timestamp <= 0)
            return;
        const auto received = LocalizedMapGate::Clock::now();
        std::lock_guard<std::mutex> lock(pair_mutex_);
        if (localized_map_mode_ && !localization_gate_.IsLocalized())
            return;
        try
        {
            // Keep room before importing another depth frame; imports are
            // bounded independently from the producer's exported generations.
            while (depths_.size() >= static_cast<std::size_t>(pair_buffer_depth_))
                depths_.erase(depths_.begin());
            // Import before retaining the descriptor, so producer export-slot
            // reuse cannot revoke a buffer waiting for its exact image pose.
            auto imported = std::make_shared<ImportedBuffer>(message->token);
            depths_[timestamp] = {message, std::move(imported), received};
            TryPairLocked(timestamp);
            TrimMapsLocked();
            // An unmatched import also establishes a release deadline while
            // the worker has no paired cloud to process.
            pair_cv_.notify_one();
        }
        catch (const std::exception& error)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000, "navigation depth rejected: %s", error.what());
        }
    }

    void GravityCallback(const Vector3Stamped::ConstSharedPtr message)
    {
        if (!gravity_alignment_enabled_)
        {
            return;
        }
        if (!message->header.frame_id.empty() && message->header.frame_id != vio_world_frame_)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "gravity frame is %s, expected %s; sample ignored",
                message->header.frame_id.c_str(), vio_world_frame_.c_str());
            return;
        }
        const std::array<double, 3> gravity_vio_world{
            message->vector.x, message->vector.y, message->vector.z};
        const double norm = VectorNorm(gravity_vio_world);
        if (!std::isfinite(norm) || norm < gravity_min_norm_m_s2_ || norm > gravity_max_norm_m_s2_)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "gravity norm %.3f is outside [%.3f, %.3f] m/s^2; sample ignored", norm,
                gravity_min_norm_m_s2_, gravity_max_norm_m_s2_);
            return;
        }

        const auto unaligned_gravity = NormalizedVector(
            RotateVector(unaligned_world_from_vio_world_.rotation, gravity_vio_world));
        constexpr std::array<double, 3> kTargetGravity{0.0, 0.0, -1.0};
        const double radians_per_degree = std::acos(-1.0) / 180.0;
        const double minimum_consistency =
            std::cos(gravity_max_deviation_deg_ * radians_per_degree);

        std::lock_guard<std::mutex> lock(gravity_mutex_);
        if (gravity_alignment_ready_)
        {
            const auto corrected = RotateVector(
                gravity_aligned_world_from_unaligned_world_.rotation, unaligned_gravity);
            const double error_degrees =
                std::acos(std::clamp(
                    DotProduct(NormalizedVector(corrected), kTargetGravity), -1.0, 1.0)) /
                radians_per_degree;
            if (error_degrees > 2.0 * gravity_max_deviation_deg_)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                    "latched world gravity differs from current estimate by %.2f deg; "
                    "alignment remains fixed to protect the map",
                    error_degrees);
            }
            return;
        }

        if (gravity_sample_count_ > 0)
        {
            const auto current_mean = NormalizedVector(gravity_sample_sum_);
            if (DotProduct(current_mean, unaligned_gravity) < minimum_consistency)
            {
                gravity_sample_sum_ = {0.0, 0.0, 0.0};
                gravity_sample_count_ = 0;
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "gravity direction changed before initialization; restarting sample window");
            }
        }
        for (std::size_t index = 0; index < gravity_sample_sum_.size(); ++index)
        {
            gravity_sample_sum_[index] += unaligned_gravity[index];
        }
        ++gravity_sample_count_;
        if (gravity_sample_count_ < gravity_alignment_samples_)
        {
            return;
        }

        const auto mean_gravity = NormalizedVector(gravity_sample_sum_);
        gravity_aligned_world_from_unaligned_world_.rotation =
            RotationBetweenVectors(mean_gravity, kTargetGravity);
        gravity_aligned_world_from_unaligned_world_.translation = {0.0, 0.0, 0.0};
        gravity_alignment_ready_ = true;

        const Transform world_from_vio_world =
            Compose(gravity_aligned_world_from_unaligned_world_, unaligned_world_from_vio_world_);
        const auto quaternion = RotationToQuaternion(world_from_vio_world.rotation);
        RCLCPP_INFO(get_logger(),
            "gravity alignment locked after %d samples: raw_vio_gravity=[%.5f %.5f %.5f] "
            "world_from_vio_world.translation=[0 0 0] quaternion_xyzw=[%.6f %.6f %.6f %.6f]",
            gravity_sample_count_, gravity_vio_world[0], gravity_vio_world[1], gravity_vio_world[2],
            quaternion[0], quaternion[1], quaternion[2], quaternion[3]);
    }

    void TryPairLocked(std::int64_t timestamp)
    {
        ExpirePendingDepths(
            depths_, PendingDepthClock::now(), std::chrono::milliseconds(maximum_pair_age_ms_));
        const auto pose = image_poses_.find(timestamp);
        const auto depth = depths_.find(timestamp);
        if (pose == image_poses_.end() || depth == depths_.end())
        {
            return;
        }
        pairs_.push_back({pose->second, depth->second});
        image_poses_.erase(pose);
        depths_.erase(depth);
        while (pairs_.size() > static_cast<std::size_t>(queue_depth_))
        {
            pairs_.pop_front();
            dropped_pairs_.fetch_add(1U, std::memory_order_relaxed);
        }
        pair_cv_.notify_one();
    }

    void TrimMapsLocked()
    {
        while (image_poses_.size() > static_cast<std::size_t>(pair_buffer_depth_))
        {
            image_poses_.erase(image_poses_.begin());
        }
        while (depths_.size() > static_cast<std::size_t>(pair_buffer_depth_))
        {
            depths_.erase(depths_.begin());
        }
    }

    std::vector<uav_navigation_shm::PointXYZ> ProjectDepth(
        const DepthMessage& depth, const ImportedBuffer& imported, DepthSamplingStats& sampling)
    {
        if (depth.version == 0U || depth.encoding != kDepthEncodingFloat32Meters ||
            depth.width == 0U || depth.height == 0U || depth.stride_bytes % sizeof(float) != 0U ||
            depth.stride_bytes < static_cast<std::uint64_t>(depth.width) * sizeof(float) ||
            static_cast<std::uint64_t>(depth.height - 1U) * depth.stride_bytes +
                    static_cast<std::uint64_t>(depth.width) * sizeof(float) >
                imported.Size() ||
            !std::isfinite(depth.fx) || !std::isfinite(depth.fy) || !std::isfinite(depth.cx) ||
            !std::isfinite(depth.cy) || !(depth.fx > 0.0) || !(depth.fy > 0.0))
        {
            throw std::runtime_error("invalid DmaDepthFrameDesc");
        }

        return depth_sampler_.Sample(
            {imported.Data(), depth.width, depth.height, depth.stride_bytes, depth.fx, depth.fy,
                depth.cx, depth.cy},
            depth_sampling_, &sampling);
    }

    void WorkerLoop()
    {
        auto stats_start = std::chrono::steady_clock::now();
        auto next_publish = stats_start;
        const auto publish_period = cloud_publish_hz_ > 0.0
            ? std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(1.0 / cloud_publish_hz_))
            : std::chrono::steady_clock::duration::zero();
        std::uint64_t published = 0U;
        std::uint64_t points = 0U;
        std::uint64_t edge_points = 0U;
        std::uint64_t rejected_flying_pixels = 0U;
        while (!stopping_.load())
        {
            Pair pair;
            {
                std::unique_lock<std::mutex> lock(pair_mutex_);
                // Expire unmatched imports even when depth delivery stops, and
                // retain latest-pair replacement until the cloud deadline.
                WaitForPairAndExpireDepths(
                    lock, pair_cv_, depths_, std::chrono::milliseconds(maximum_pair_age_ms_),
                    next_publish, [this]() { return stopping_.load(); },
                    [this]() { return !pairs_.empty(); });
                if (stopping_.load())
                {
                    return;
                }
                if (pairs_.empty())
                    continue;
                pair = std::move(pairs_.back());
                dropped_pairs_.fetch_add(pairs_.size() - 1U, std::memory_order_relaxed);
                pairs_.clear();
            }
            const auto now = std::chrono::steady_clock::now();
            if (!IsGravityAlignmentReady())
            {
                continue;
            }
            next_publish = now + publish_period;
            try
            {
                const auto maximum_age = std::chrono::milliseconds(maximum_pair_age_ms_);
                const auto received = std::min(pair.pose.received, pair.depth.received);
                if (now - received > maximum_age)
                    continue;
                {
                    std::lock_guard<std::mutex> lock(pair_mutex_);
                    if (localized_map_mode_ &&
                        !localization_gate_.Current(
                            pair.pose.generation, received, now, maximum_age))
                        continue;
                }
                std::vector<uav_navigation_shm::PointXYZ> cloud;
                DepthSamplingStats sampling;
                {
                    CpuRead read(pair.depth.imported->Fd());
                    cloud = ProjectDepth(*pair.depth.message, *pair.depth.imported, sampling);
                    read.Finish();
                }
                if (sampling.budget_rejected_extra_points > 0U)
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                        "adaptive depth budget retained %zu/%zu edge points and all %zu baseline "
                        "points",
                        sampling.extra_points, sampling.extra_candidates, sampling.baseline_points);
                }
                Odometry sensor = MakeSensorOdometry(*pair.pose.message, *pair.depth.message);
                std::lock_guard<std::mutex> lock(pair_mutex_);
                if (localized_map_mode_ &&
                    !localization_gate_.Current(pair.pose.generation, received,
                        LocalizedMapGate::Clock::now(), maximum_age))
                    continue;
                shm_writer_->WriteCloud(
                    MakePoseRecord(sensor), cloud.data(), static_cast<std::uint32_t>(cloud.size()));
                Odometry sensor_tf = sensor;
                if (sensor_tf_from_base_)
                {
                    sensor_tf.header.frame_id = base_frame_;
                    SetPose(sensor_tf,
                        SensorTfPose(true, Transform{}, base_from_left_,
                            TransformFromDepth(*pair.depth.message)));
                }
                PublishTransform(sensor_tf);
                ++published;
                points += cloud.size();
                edge_points += sampling.extra_points;
                rejected_flying_pixels += sampling.rejected_flying_pixels;
            }
            catch (const std::exception& error)
            {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000, "navigation frame dropped: %s", error.what());
            }
            if (now - stats_start >= std::chrono::seconds(5))
            {
                const double average_points = published > 0U
                    ? static_cast<double>(points) / static_cast<double>(published)
                    : 0.0;
                RCLCPP_INFO(get_logger(),
                    "bridge stats: frames=%lu avg_points=%.0f edge_points=%lu overwritten=%lu "
                    "transport=POSIX_SHM rejected_flying_pixels=%lu",
                    static_cast<unsigned long>(published), average_points,
                    static_cast<unsigned long>(edge_points),
                    static_cast<unsigned long>(
                        dropped_pairs_.exchange(0U, std::memory_order_relaxed)),
                    static_cast<unsigned long>(rejected_flying_pixels));
                stats_start = now;
                published = 0U;
                points = 0U;
                edge_points = 0U;
                rejected_flying_pixels = 0U;
            }
        }
    }

    bool localized_map_mode_{false};
    bool enable_map_alignment_{false};
    std::string map_frame_;
    std::string native_map_frame_;
    std::string slam_status_topic_;
    int maximum_pair_age_ms_{500};
    Transform map_from_native_map_;
    LocalizedMapGate localization_gate_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr slam_status_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr local_tracking_mode_sub_;
    std::unique_ptr<MapAlignment> map_alignment_;
    std::int64_t last_map_alignment_published_stamp_{0};
    MapAlignment::Clock::duration map_alignment_topic_period_{};
    bool map_alignment_pair_published_{false};
    std::string paired_state_;
    std::uint64_t paired_generation_{0U};
    Transform paired_alignment_;
    MapAlignment::Clock::time_point paired_at_{};
    std::uint64_t reported_local_jumps_{0U};
    rclcpp::Subscription<Odometry>::SharedPtr global_map_pose_sub_;
    rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr map_to_odom_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr localization_state_pub_;
    rclcpp::Publisher<Odometry>::SharedPtr map_odom_pub_;
    std::optional<builtin_interfaces::msg::Time> last_valid_map_odom_stamp_;
    std::string image_pose_topic_;
    std::string depth_topic_;
    std::string gravity_topic_;
    std::string shm_name_;
    std::string world_frame_;
    std::string vio_world_frame_;
    std::string base_frame_;
    std::string depth_frame_;
    std::string left_camera_frame_;
    int queue_depth_{2};
    int pair_buffer_depth_{16};
    DepthSamplingOptions depth_sampling_;
    DepthSampler depth_sampler_;
    double cloud_publish_hz_{0.0};
    bool publish_tf_{true};
    bool sensor_tf_from_base_{false};
    bool gravity_alignment_enabled_{true};
    int gravity_alignment_samples_{30};
    double gravity_min_norm_m_s2_{7.0};
    double gravity_max_norm_m_s2_{12.5};
    double gravity_max_deviation_deg_{5.0};
    Transform base_from_left_;
    Transform left_from_base_;
    Transform unaligned_world_from_vio_world_;

    std::unique_ptr<uav_navigation_shm::Writer> shm_writer_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
    bool vio_world_transform_published_{false};
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
    rclcpp::Subscription<Odometry>::SharedPtr image_pose_sub_;
    rclcpp::Subscription<DepthMessage>::SharedPtr depth_sub_;
    rclcpp::Subscription<Vector3Stamped>::SharedPtr gravity_sub_;

    mutable std::mutex gravity_mutex_;
    Transform gravity_aligned_world_from_unaligned_world_;
    std::array<double, 3> gravity_sample_sum_{0.0, 0.0, 0.0};
    int gravity_sample_count_{0};
    bool gravity_alignment_ready_{false};

    std::map<std::int64_t, PoseInput> image_poses_;
    std::map<std::int64_t, DepthInput> depths_;
    std::deque<Pair> pairs_;
    std::mutex pair_mutex_;
    std::condition_variable pair_cv_;
    std::thread worker_;
    std::atomic<bool> stopping_{false};
    std::atomic<std::uint64_t> dropped_pairs_{0U};
    bool sys_initialized_{false};
    bool vb_initialized_{false};
};

}  // namespace navigation_bridge

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    try
    {
        rclcpp::spin(std::make_shared<navigation_bridge::NavigationBridgeNode>());
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("navigation_bridge"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
