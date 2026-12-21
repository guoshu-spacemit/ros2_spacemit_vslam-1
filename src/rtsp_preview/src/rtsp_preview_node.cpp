/**
 * @file rtsp_preview_node.cpp
 * @brief Encode MPP frames as RTSP with optional status and trajectory overlays.
 */
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <linux/dma-buf.h>
#include <sys/ioctl.h>

#include "common/lifecycle/async_lifecycle_node.h"
#include "common/msg/feature_point_array.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "mpp_msgs/msg/mpp_video_frame_desc.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "navigation_preview.h"
#include "vio_trajectory_panel.h"

extern "C"
{
#include "mux/mux_api.h"
#include "sys/sys_api.h"
#include "sys/vb_api.h"
#include "v2d/v2d_api.h"
#include "venc/venc_api.h"
}

#ifdef SUCCESS
#undef SUCCESS
#endif
#ifdef FAILURE
#undef FAILURE
#endif

namespace
{

class ImportedBuffer
{
public:
    explicit ImportedBuffer(std::uint64_t token)
    {
        if (VB_Import(token, &handle_) != 0 || handle_ == 0)
        {
            throw std::runtime_error("VB_Import failed");
        }
    }

    ~ImportedBuffer()
    {
        if (handle_ != 0)
        {
            (void)VB_ReleaseBuffer(handle_);
        }
    }

    ImportedBuffer(const ImportedBuffer&) = delete;
    ImportedBuffer& operator=(const ImportedBuffer&) = delete;

    UL Get() const { return handle_; }

private:
    UL handle_{0};
};

class DmaBufCpuWrite
{
public:
    explicit DmaBufCpuWrite(int fd) : fd_(fd)
    {
        Sync(DMA_BUF_SYNC_START | DMA_BUF_SYNC_RW);
        active_ = true;
    }

    ~DmaBufCpuWrite()
    {
        if (active_)
        {
            dma_buf_sync sync_data{DMA_BUF_SYNC_END | DMA_BUF_SYNC_RW};
            (void)::ioctl(fd_, DMA_BUF_IOCTL_SYNC, &sync_data);
        }
    }

    DmaBufCpuWrite(const DmaBufCpuWrite&) = delete;
    DmaBufCpuWrite& operator=(const DmaBufCpuWrite&) = delete;

    void Finish()
    {
        Sync(DMA_BUF_SYNC_END | DMA_BUF_SYNC_RW);
        active_ = false;
    }

private:
    void Sync(std::uint64_t flags)
    {
        dma_buf_sync sync_data{flags};
        if (::ioctl(fd_, DMA_BUF_IOCTL_SYNC, &sync_data) != 0)
        {
            throw std::runtime_error(
                "DMA_BUF_IOCTL_SYNC failed: " + std::string(std::strerror(errno)));
        }
    }

    int fd_{-1};
    bool active_{false};
};

std::uint64_t StampMicroseconds(const builtin_interfaces::msg::Time& stamp)
{
    return static_cast<std::uint64_t>(stamp.sec) * 1000000ULL +
        static_cast<std::uint64_t>(stamp.nanosec) / 1000ULL;
}

void FillNv12Rectangle(std::uint8_t* base, int image_width, int image_height, int x, int y,
    int width, int height, std::uint32_t packed_yuv)
{
    if (base == nullptr || width <= 0 || height <= 0)
        return;

    const auto y_value = static_cast<std::uint8_t>(packed_yuv);
    const auto u_value = static_cast<std::uint8_t>(packed_yuv >> 8U);
    const auto v_value = static_cast<std::uint8_t>(packed_yuv >> 16U);

    for (int row = y; row < y + height; ++row)
    {
        std::memset(base + static_cast<std::size_t>(row) * image_width + x, y_value,
            static_cast<std::size_t>(width));
    }

    // An NV12 chroma sample covers a 2x2 luma block. Update every sample
    // touched by the rectangle, including an odd-coordinate edge.
    auto* uv = base + static_cast<std::size_t>(image_width) * image_height;
    const int uv_x_begin = x & ~1;
    const int uv_x_end = std::min(image_width, (x + width + 1) & ~1);
    const int uv_y_begin = y / 2;
    const int uv_y_end = std::min(image_height / 2, (y + height + 1) / 2);
    for (int row = uv_y_begin; row < uv_y_end; ++row)
    {
        auto* line = uv + static_cast<std::size_t>(row) * image_width;
        for (int column = uv_x_begin; column < uv_x_end; column += 2)
        {
            line[column] = u_value;
            line[column + 1] = v_value;
        }
    }
}

void DrawNv12Point(std::uint8_t* base, int image_width, int image_height, int x, int y, int radius,
    std::uint32_t packed_yuv)
{
    const int diameter = radius * 2 + 1;
    FillNv12Rectangle(
        base, image_width, image_height, x - radius, y - radius, diameter, diameter, packed_yuv);
}

using Glyph = std::array<std::uint8_t, 7>;

Glyph GlyphFor(char character)
{
    if (character >= 'a' && character <= 'z')
    {
        character = static_cast<char>(character - 'a' + 'A');
    }
    switch (character)
    {
    case '0':
        return {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E};
    case '1':
        return {0x04, 0x0C, 0x14, 0x04, 0x04, 0x04, 0x1F};
    case '2':
        return {0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F};
    case '3':
        return {0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E};
    case '4':
        return {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02};
    case '5':
        return {0x1F, 0x10, 0x10, 0x1E, 0x01, 0x01, 0x1E};
    case '6':
        return {0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E};
    case '7':
        return {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08};
    case '8':
        return {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E};
    case '9':
        return {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E};
    case 'A':
        return {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11};
    case 'B':
        return {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E};
    case 'C':
        return {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E};
    case 'D':
        return {0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E};
    case 'E':
        return {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F};
    case 'F':
        return {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10};
    case 'G':
        return {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F};
    case 'H':
        return {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11};
    case 'I':
        return {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x1F};
    case 'J':
        return {0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C};
    case 'K':
        return {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11};
    case 'L':
        return {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F};
    case 'M':
        return {0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11};
    case 'N':
        return {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11};
    case 'O':
        return {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E};
    case 'P':
        return {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10};
    case 'Q':
        return {0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D};
    case 'R':
        return {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11};
    case 'S':
        return {0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E};
    case 'T':
        return {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04};
    case 'U':
        return {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E};
    case 'V':
        return {0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04};
    case 'W':
        return {0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A};
    case 'X':
        return {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11};
    case 'Y':
        return {0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04};
    case 'Z':
        return {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F};
    case '%':
        return {0x19, 0x1A, 0x04, 0x04, 0x08, 0x0B, 0x13};
    case '-':
        return {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00};
    case ':':
        return {0x00, 0x04, 0x04, 0x00, 0x04, 0x04, 0x00};
    case '.':
        return {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C};
    default:
        return {};
    }
}

template <typename DrawPixel>
void DrawTextPixels(int image_width, int image_height, int x, int y, const char* text, int scale,
    DrawPixel draw_pixel)
{
    if (text == nullptr || scale <= 0)
        return;

    int cursor_x = x;
    for (const char* character = text; *character != '\0'; ++character)
    {
        const Glyph glyph = GlyphFor(*character);
        for (int row = 0; row < 7; ++row)
        {
            for (int column = 0; column < 5; ++column)
            {
                if ((glyph[static_cast<std::size_t>(row)] & (1U << (4 - column))) == 0)
                {
                    continue;
                }
                const int pixel_x = cursor_x + column * scale;
                const int pixel_y = y + row * scale;
                if (pixel_x < 0 || pixel_y < 0 || pixel_x + scale > image_width ||
                    pixel_y + scale > image_height)
                {
                    continue;
                }
                draw_pixel(pixel_x, pixel_y);
            }
        }
        cursor_x += 6 * scale;
        if (cursor_x >= image_width)
            return;
    }
}

void DrawNv12Text(std::uint8_t* base, int image_width, int image_height, int x, int y,
    const char* text, int scale, std::uint32_t packed_yuv)
{
    if (base == nullptr)
        return;
    DrawTextPixels(image_width, image_height, x, y, text, scale,
        [&](int pixel_x, int pixel_y)
        {
            FillNv12Rectangle(
                base, image_width, image_height, pixel_x, pixel_y, scale, scale, packed_yuv);
        });
}

constexpr int kCpuCoreCount = 16;
constexpr int kCpuPanelWidth = 320;
constexpr int kCpuPanelHeight = 88;
// K3 V2D requires a 16-pixel-aligned destination origin for this NV12 blit.
constexpr int kCpuPanelInset = 16;
constexpr auto kCpuSampleInterval = std::chrono::milliseconds(250);
constexpr auto kVioSampleInterval = std::chrono::milliseconds(500);
constexpr U32 kLas2PanelGap = 8;
constexpr auto kTrajectoryDrawInterval = std::chrono::milliseconds(66);
constexpr auto kNavigationDrawInterval = std::chrono::milliseconds(200);
constexpr int kNavigationCameraWidth = 384;
constexpr int kNavigationPanelX = 416;
constexpr int kNavigationPanelInset = 16;

struct CpuTicks
{
    std::uint64_t total;
    std::uint64_t idle;
};

using CpuTickSnapshot = std::array<std::optional<CpuTicks>, kCpuCoreCount>;
using CpuLoad = std::array<std::optional<int>, kCpuCoreCount>;

CpuTickSnapshot ReadCpuTicks()
{
    CpuTickSnapshot result{};
    std::ifstream stats("/proc/stat");
    std::string line;
    while (std::getline(stats, line) && line.compare(0, 3, "cpu") == 0)
    {
        std::istringstream row(line);
        std::string name;
        row >> name;
        int core = 0;
        const auto end = name.data() + name.size();
        const auto parsed = std::from_chars(name.data() + 3, end, core);
        if (parsed.ec != std::errc{} || parsed.ptr != end || core < 0 || core >= kCpuCoreCount)
        {
            continue;
        }
        std::uint64_t user, nice, system, idle, iowait, irq, softirq, steal;
        if (row >> user >> nice >> system >> idle >> iowait >> irq >> softirq >> steal)
        {
            result[core] = CpuTicks{
                user + nice + system + idle + iowait + irq + softirq + steal, idle + iowait};
        }
    }
    return result;
}

CpuLoad CalculateCpuLoad(const CpuTickSnapshot& previous, const CpuTickSnapshot& current)
{
    CpuLoad load{};
    for (int core = 0; core < kCpuCoreCount; ++core)
    {
        if (!previous[core] || !current[core])
            continue;
        const auto& before = *previous[core];
        const auto& after = *current[core];
        if (after.total <= before.total || after.idle < before.idle)
            continue;
        const auto total = after.total - before.total;
        const auto idle = std::min(total, after.idle - before.idle);
        load[core] = static_cast<int>((100 * (total - idle) + total / 2) / total);
    }
    return load;
}

void DrawCpuLoadPanel(std::uint8_t* nv12, const CpuLoad& load, std::optional<double> vio_fps)
{
    constexpr std::uint32_t kBackground = 0x007c8424U;
    constexpr std::uint32_t kBorder = 0x00788640U;
    constexpr std::uint32_t kTitle = 0x007983d6U;
    constexpr std::uint32_t kLabel = 0x007588a4U;
    constexpr std::uint32_t kTrack = 0x00798639U;
    constexpr std::uint32_t kTeal = 0x00418b99U;
    constexpr std::uint32_t kAmber = 0x00a349afU;
    constexpr std::uint32_t kCoral = 0x00c2668cU;
    constexpr std::uint32_t kMuted = 0x00768862U;
    constexpr int kBarWidth = 26;
    const auto fill = [nv12](int x, int y, int width, int height, std::uint32_t color)
    { FillNv12Rectangle(nv12, kCpuPanelWidth, kCpuPanelHeight, x, y, width, height, color); };
    const auto text = [nv12](int x, int y, const char* value, std::uint32_t color)
    { DrawNv12Text(nv12, kCpuPanelWidth, kCpuPanelHeight, x, y, value, 2, color); };
    fill(0, 0, kCpuPanelWidth, kCpuPanelHeight, kBackground);
    fill(0, 0, 2, kCpuPanelHeight, kTeal);
    fill(12, 28, 296, 2, kBorder);
    text(12, 8, "CPU LOAD", kTitle);
    char vio[20] = "VIO --";
    if (vio_fps)
    {
        std::snprintf(vio, sizeof(vio), "VIO %.*f", *vio_fps < 99.95 ? 1 : 0, *vio_fps);
    }
    const int vio_x = (kCpuPanelWidth - static_cast<int>(std::strlen(vio)) * 12) / 2 + 4;
    text(vio_x, 8, vio, vio_fps ? kTitle : kMuted);

    int sum = 0;
    int populated = 0;
    for (int core = 0; core < kCpuCoreCount; ++core)
    {
        const int x = 16 + (core % 8) * 38;
        const int y = 34 + (core / 8) * 24;
        const char number[] = {
            static_cast<char>('0' + core / 10), static_cast<char>('0' + core % 10), '\0'};
        text(x + 2, y, number, load[core] ? kLabel : kMuted);
        fill(x, y + 16, kBarWidth, 4, kTrack);
        if (!load[core])
            continue;
        const int percent = *load[core];
        const auto color = percent >= 85 ? kCoral : (percent >= 60 ? kAmber : kTeal);
        const int bar = 2 * ((percent * (kBarWidth / 2) + 50) / 100);
        fill(x, y + 16, bar, 4, color);
        sum += percent;
        ++populated;
    }
    char average[16] = "AVG --";
    if (populated)
    {
        std::snprintf(average, sizeof(average), "AVG %d%%", (sum + populated / 2) / populated);
    }
    const int average_x = kCpuPanelWidth - 12 - static_cast<int>(std::strlen(average)) * 12 + 2;
    text(average_x, 8, average, kLabel);
}

}  // namespace

namespace rtsp_preview
{

class RtspPreviewNode final : public common::lifecycle::AsyncLifecycleNode
{
public:
    using Frame = mpp_msgs::msg::MppVideoFrameDesc;
    using Features = common::msg::FeaturePointArray;

    explicit RtspPreviewNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : AsyncLifecycleNode("rtsp_preview", options)
    {
        input_topic_ = declare_parameter<std::string>("input_topic", "/camera/left/frame_desc");
        codec_name_ = declare_parameter<std::string>("codec", "h264");
        requested_width_ = declare_parameter<int>("width", 0);
        requested_height_ = declare_parameter<int>("height", 0);
        bottom_left_canvas_ = declare_parameter<bool>("bottom_left_canvas", false);
        cpu_load_panel_ = declare_parameter<bool>("cpu_load_panel", false);
        las2_preview_topic_ = declare_parameter<std::string>("las2_preview_topic", "");
        vio_tracking_mode_topic_ =
            declare_parameter<std::string>("vio_tracking_mode_topic", "/vio/tracking_mode");
        vio_trajectory_panel_enabled_ = declare_parameter<bool>("vio_trajectory_panel", false);
        navigation_panel_enabled_ = declare_parameter<bool>("navigation_panel", false);
        trajectory_pose_topic_ =
            declare_parameter<std::string>("trajectory_pose_topic", "/vio/pose/image");
        trajectory_gravity_topic_ =
            declare_parameter<std::string>("trajectory_gravity_topic", "/vio/gravity");
        trajectory_touch_socket_ = declare_parameter<std::string>("trajectory_touch_socket", "");
        base_from_left_translation_ =
            declare_parameter<std::vector<double>>("base_from_left.translation", {0.0, 0.0, 0.0});
        base_from_left_rotation_ = declare_parameter<std::vector<double>>(
            "base_from_left.quaternion_xyzw", {-0.5, 0.5, -0.5, 0.5});
        fps_ = declare_parameter<int>("fps", 30);
        bitrate_ = declare_parameter<int>("bitrate", 4000000);
        gop_ = declare_parameter<int>("gop", 30);
        rtsp_url_ = declare_parameter<std::string>("rtsp_url", "rtsp://0.0.0.0:8554/live");
        rtp_timestamp_source_ = declare_parameter<std::string>("rtp_timestamp_source", "arrival");
        venc_channel_ = declare_parameter<int>("venc_channel", 0);
        mux_channel_ = declare_parameter<int>("mux_channel", 0);
        stream_timeout_ms_ = declare_parameter<int>("stream_timeout_ms", 20);
        feature_topic_ = declare_parameter<std::string>("feature_topic", "/vio/features");
        feature_overlay_enabled_ = declare_parameter<bool>("feature_overlay_enabled", false);
        max_feature_age_ms_ = declare_parameter<int>("max_feature_age_ms", 1000);
        max_feature_points_ = declare_parameter<int>("max_feature_points", 450);
        feature_radius_ = declare_parameter<int>("feature_radius", 2);
        overlay_color_yuv_ = declare_parameter<int>("overlay_color_yuv", 0x00FF4C52);
        overlay_pool_depth_ = declare_parameter<int>("overlay_pool_depth", 3);
        frame_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        feature_callback_group_ =
            create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    }

    ~RtspPreviewNode() override { ReleaseResources(); }

private:
    using CallbackReturn =
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

    CallbackReturn on_configure(const rclcpp_lifecycle::State&) override
    {
        try
        {
            ValidateParameters();
            if (vio_trajectory_panel_enabled_)
            {
                const auto& t = base_from_left_translation_;
                const auto& q = base_from_left_rotation_;
                trajectory_panel_ = std::make_shared<VioTrajectoryPanel>(
                    Eigen::Vector3d(t[0], t[1], t[2]), Eigen::Quaterniond(q[3], q[0], q[1], q[2]));
                trajectory_publisher_gid_.reset();
            }
            if (navigation_panel_enabled_)
            {
                navigation_preview_ = std::make_shared<NavigationPreview>();
            }
            if (!trajectory_touch_socket_.empty())
            {
                trajectory_touch_ = std::make_unique<TrajectoryTouch>(trajectory_touch_socket_);
            }

            RCLCPP_INFO(get_logger(),
                "MPP RTSP configured: input=%s requested=%dx%d "
                "(0x0=auto) fps=%d codec=%s "
                "bitrate=%d gop=%d rtp_timestamp=%s url=%s",
                input_topic_.c_str(), requested_width_, requested_height_, fps_,
                codec_name_.c_str(), bitrate_, gop_, rtp_timestamp_source_.c_str(),
                rtsp_url_.c_str());
            RCLCPP_INFO(get_logger(), "feature overlay=%s topic=%s",
                feature_overlay_enabled_ ? "enabled" : "disabled", feature_topic_.c_str());
            return CallbackReturn::SUCCESS;
        }
        catch (const std::exception& error)
        {
            RCLCPP_ERROR(get_logger(), "configure failed: %s", error.what());
            ReleaseResources();
            return CallbackReturn::FAILURE;
        }
    }

    CallbackReturn on_activate(const rclcpp_lifecycle::State&) override
    {
        if (cpu_load_panel_)
        {
            vio_frames_.store(0, std::memory_order_relaxed);
            vio_fps_.reset();
            vio_sample_at_ = std::chrono::steady_clock::now();
            next_vio_sample_ = vio_sample_at_ + kVioSampleInterval;
        }
        auto qos = rclcpp::QoS(rclcpp::KeepLast(2));
        qos.best_effort();
        qos.durability_volatile();
        rclcpp::SubscriptionOptions frame_options;
        frame_options.callback_group = frame_callback_group_;
        subscription_ = create_subscription<Frame>(
            input_topic_, qos,
            [this](Frame::ConstSharedPtr message, const rclcpp::MessageInfo& info)
            { OnFrame(*message, info); }, frame_options);
        if (!las2_preview_topic_.empty())
        {
            if (!las2_preview_callback_group_)
            {
                las2_preview_callback_group_ =
                    create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            }
            rclcpp::SubscriptionOptions preview_options;
            preview_options.callback_group = las2_preview_callback_group_;
            las2_preview_subscription_ = create_subscription<Frame>(
                las2_preview_topic_, rclcpp::SensorDataQoS().keep_last(1),
                [this](Frame::ConstSharedPtr message)
                {
                    std::lock_guard<std::mutex> lock(las2_preview_mutex_);
                    latest_las2_preview_ = std::move(message);
                    las2_preview_received_.fetch_add(1, std::memory_order_relaxed);
                },
                preview_options);
        }
        if (feature_overlay_enabled_)
        {
            rclcpp::SubscriptionOptions feature_options;
            feature_options.callback_group = feature_callback_group_;
            feature_subscription_ =
                create_subscription<Features>(feature_topic_, rclcpp::SensorDataQoS(),
                    std::bind(&RtspPreviewNode::OnFeatures, this, std::placeholders::_1),
                    feature_options);
        }
        if (cpu_load_panel_)
        {
            rclcpp::SubscriptionOptions status_options;
            status_options.callback_group = feature_callback_group_;
            vio_status_subscription_ = create_subscription<std_msgs::msg::String>(
                vio_tracking_mode_topic_, rclcpp::SensorDataQoS().keep_last(64),
                [this](std_msgs::msg::String::ConstSharedPtr message)
                {
                    // The VIO node publishes one of these states after each Track return.
                    const auto& mode = message->data;
                    if (mode == "VIO" || mode == "VO" || mode == "VO - IMU INIT" ||
                        mode == "IMU ONLY" || mode == "LOST")
                    {
                        vio_frames_.fetch_add(1, std::memory_order_relaxed);
                    }
                },
                status_options);
        }
        if (trajectory_panel_)
        {
            rclcpp::SubscriptionOptions pose_options;
            pose_options.callback_group = feature_callback_group_;
            trajectory_pose_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
                trajectory_pose_topic_, rclcpp::SensorDataQoS().keep_last(16),
                [this, panel = trajectory_panel_](nav_msgs::msg::Odometry::ConstSharedPtr message,
                    const rclcpp::MessageInfo& info)
                {
                    std::array<std::uint8_t, RMW_GID_STORAGE_SIZE> gid{};
                    std::copy_n(
                        info.get_rmw_message_info().publisher_gid.data, gid.size(), gid.begin());
                    const bool new_publisher =
                        trajectory_publisher_gid_ && *trajectory_publisher_gid_ != gid;
                    trajectory_publisher_gid_ = gid;
                    const auto& p = message->pose.pose.position;
                    const auto& q = message->pose.pose.orientation;
                    const auto& stamp = message->header.stamp;
                    panel->UpdatePose(message->header.frame_id,
                        static_cast<std::int64_t>(stamp.sec) * 1'000'000'000 + stamp.nanosec,
                        {p.x, p.y, p.z}, {q.w, q.x, q.y, q.z}, new_publisher);
                },
                pose_options);
            trajectory_gravity_subscription_ =
                create_subscription<geometry_msgs::msg::Vector3Stamped>(
                    trajectory_gravity_topic_, rclcpp::SensorDataQoS(),
                    [panel = trajectory_panel_](
                        geometry_msgs::msg::Vector3Stamped::ConstSharedPtr message)
                    {
                        const auto& v = message->vector;
                        panel->UpdateGravity(message->header.frame_id, {v.x, v.y, v.z});
                    },
                    pose_options);
        }
        if (navigation_preview_)
        {
            const auto latched = rclcpp::QoS(1).reliable().transient_local();
            const auto transform_callback = [preview = navigation_preview_](bool is_static)
            {
                return [preview, is_static](tf2_msgs::msg::TFMessage::ConstSharedPtr message)
                {
                    for (const auto& transform : message->transforms)
                    {
                        preview->SetTransform(transform, is_static);
                    }
                };
            };
            navigation_tf_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
                "/tf", rclcpp::QoS(100).best_effort(), transform_callback(false));
            navigation_static_tf_subscription_ =
                create_subscription<tf2_msgs::msg::TFMessage>("/tf_static",
                    rclcpp::QoS(100).reliable().transient_local(), transform_callback(true));
            using Cloud = sensor_msgs::msg::PointCloud2;
            navigation_map_subscription_ = create_subscription<Cloud>("/navigation/map_cloud",
                latched, [preview = navigation_preview_](Cloud::ConstSharedPtr cloud)
                { preview->SetCloud(std::move(cloud), true); });
            navigation_live_subscription_ = create_subscription<Cloud>("/grid_map/occupancy",
                rclcpp::SensorDataQoS().keep_last(1),
                [preview = navigation_preview_](Cloud::ConstSharedPtr cloud)
                { preview->SetCloud(std::move(cloud), false); });
            navigation_state_subscription_ = create_subscription<std_msgs::msg::String>(
                "/navigation/localization_state", latched,
                [preview = navigation_preview_](std_msgs::msg::String::ConstSharedPtr message)
                { preview->SetState(message->data); });
        }
        started_ = std::chrono::steady_clock::now();
        RCLCPP_INFO(get_logger(), "RTSP input processing activated");
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override
    {
        subscription_.reset();
        las2_preview_subscription_.reset();
        {
            std::lock_guard<std::mutex> lock(las2_preview_mutex_);
            latest_las2_preview_.reset();
        }
        feature_subscription_.reset();
        vio_status_subscription_.reset();
        trajectory_pose_subscription_.reset();
        trajectory_gravity_subscription_.reset();
        navigation_tf_subscription_.reset();
        navigation_static_tf_subscription_.reset();
        navigation_map_subscription_.reset();
        navigation_live_subscription_.reset();
        navigation_state_subscription_.reset();
        if (venc_initialized_)
            DrainStreams(0);
        RCLCPP_INFO(get_logger(), "RTSP input processing deactivated");
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override
    {
        ReleaseResources();
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override
    {
        ReleaseResources();
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_error(const rclcpp_lifecycle::State&) override
    {
        ReleaseResources();
        return CallbackReturn::SUCCESS;
    }

    void ReleaseResources() noexcept
    {
        subscription_.reset();
        las2_preview_subscription_.reset();
        {
            std::lock_guard<std::mutex> lock(las2_preview_mutex_);
            latest_las2_preview_.reset();
        }
        feature_subscription_.reset();
        vio_status_subscription_.reset();
        trajectory_pose_subscription_.reset();
        trajectory_gravity_subscription_.reset();
        navigation_tf_subscription_.reset();
        navigation_static_tf_subscription_.reset();
        navigation_map_subscription_.reset();
        navigation_live_subscription_.reset();
        navigation_state_subscription_.reset();
        if (venc_initialized_)
            DrainStreams(0);
        ShutdownMpp();
        trajectory_touch_.reset();
        navigation_preview_.reset();
        source_.reset();
        std::lock_guard<std::mutex> lock(features_mutex_);
        latest_features_.reset();
        input_times_.clear();
        measured_input_fps_ = 0.0;
    }

    struct FeatureSnapshot
    {
        Features message;
        std::chrono::steady_clock::time_point received_at;
    };

    struct FrameSource
    {
        std::array<std::uint8_t, RMW_GID_STORAGE_SIZE> publisher_gid{};
        std::uint32_t frame_index{0};
    };

    void ValidateParameters()
    {
        if (codec_name_ == "h264")
        {
            stream_codec_ = MPP_STREAM_CODEC_H264;
            mux_codec_ = MUX_CODEC_H264;
        }
        else if (codec_name_ == "h265")
        {
            stream_codec_ = MPP_STREAM_CODEC_H265;
            mux_codec_ = MUX_CODEC_H265;
        }
        else
        {
            throw std::runtime_error("codec must be h264 or h265");
        }
        if (rtp_timestamp_source_ == "arrival")
        {
            use_source_timestamps_ = false;
        }
        else if (rtp_timestamp_source_ == "source")
        {
            use_source_timestamps_ = true;
        }
        else
        {
            throw std::runtime_error("rtp_timestamp_source must be arrival or source");
        }
        const bool automatic_dimensions = requested_width_ == 0 && requested_height_ == 0;
        const bool explicit_dimensions = requested_width_ > 0 && requested_height_ > 0 &&
            (requested_width_ % 2) == 0 && (requested_height_ % 2) == 0;
        if (!automatic_dimensions && !explicit_dimensions)
        {
            throw std::runtime_error("width and height must both be 0 (auto), or both "
                                    "be positive and even");
        }
        if (bottom_left_canvas_ &&
            (!explicit_dimensions || requested_width_ > std::numeric_limits<U16>::max() ||
                requested_height_ > std::numeric_limits<U16>::max() ||
                static_cast<std::uint64_t>(requested_width_) * requested_height_ * 3U / 2U >
                    std::numeric_limits<U32>::max()))
        {
            throw std::runtime_error(
                "bottom_left_canvas requires explicit dimensions fitting MPP NV12");
        }
        if (!las2_preview_topic_.empty() && !bottom_left_canvas_)
        {
            throw std::runtime_error("las2_preview_topic requires bottom_left_canvas");
        }
        if (cpu_load_panel_ &&
            (!bottom_left_canvas_ || requested_width_ < kCpuPanelInset + kCpuPanelWidth ||
                requested_height_ < kCpuPanelInset + kCpuPanelHeight))
        {
            throw std::runtime_error(
                "cpu_load_panel requires a bottom_left_canvas with room for the CPU panel");
        }
        if (vio_trajectory_panel_enabled_ &&
            (!bottom_left_canvas_ || requested_width_ < VioTrajectoryPanel::kWidth + 16 ||
                requested_height_ < VioTrajectoryPanel::kHeight || trajectory_pose_topic_.empty() ||
                trajectory_gravity_topic_.empty() || base_from_left_translation_.size() != 3 ||
                base_from_left_rotation_.size() != 4 ||
                (cpu_load_panel_ &&
                    TrajectoryPanelX(requested_width_) < kCpuPanelInset + kCpuPanelWidth &&
                    TrajectoryPanelY(requested_height_) < kCpuPanelInset + kCpuPanelHeight)))
        {
            throw std::runtime_error("vio_trajectory_panel requires space in the canvas, "
                                    "pose/gravity topics and a mounting transform");
        }
        if (navigation_panel_enabled_ &&
            (!bottom_left_canvas_ || vio_trajectory_panel_enabled_ || requested_width_ < 960 ||
                requested_height_ < 480))
        {
            throw std::runtime_error("navigation_panel requires a canvas of at least "
                                    "960x480 with the standalone trajectory panel off");
        }
        if (!trajectory_touch_socket_.empty() && !vio_trajectory_panel_enabled_ &&
            !navigation_panel_enabled_)
        {
            throw std::runtime_error(
                "trajectory_touch_socket requires a trajectory or navigation panel");
        }
        if (fps_ <= 0 || bitrate_ <= 0 || gop_ <= 0)
        {
            throw std::runtime_error("fps, bitrate, and gop must be positive");
        }
        if (stream_timeout_ms_ < 0 || stream_timeout_ms_ > 1000)
        {
            throw std::runtime_error("stream_timeout_ms must be in [0, 1000]");
        }
        if (max_feature_age_ms_ < 0 || max_feature_age_ms_ > 60000)
        {
            throw std::runtime_error("max_feature_age_ms must be in [0, 60000]");
        }
        if (max_feature_points_ < 0 || max_feature_points_ > 2000)
        {
            throw std::runtime_error("max_feature_points must be in [0, 2000]");
        }
        if (feature_radius_ < 1 || feature_radius_ > 8)
        {
            throw std::runtime_error("feature_radius must be in [1, 8]");
        }
        if (overlay_pool_depth_ < 2 || overlay_pool_depth_ > 16)
        {
            throw std::runtime_error("overlay_pool_depth must be in [2, 16]");
        }
        if (venc_channel_ < 0 || venc_channel_ >= VENC_MAX_CHN || mux_channel_ < 0 ||
            mux_channel_ >= MUX_MAX_CHN)
        {
            throw std::runtime_error("MPP channel ID is out of range");
        }
        if (rtsp_url_.rfind("rtsp://", 0) != 0)
        {
            throw std::runtime_error("rtsp_url must start with rtsp://");
        }
    }

    void InitializeMpp(int width, int height)
    {
        try
        {
            Require(SYS_Init(), "SYS_Init");
            sys_initialized_ = true;
            Require(VB_Init(), "VB_Init");
            vb_initialized_ = true;
            if (bottom_left_canvas_ || feature_overlay_enabled_)
            {
                VbPoolCfg pool{};
                pool.u32BufSize = static_cast<U32>(static_cast<std::uint64_t>(width) *
                    static_cast<std::uint64_t>(height) * 3U / 2U);
                pool.u32BufCnt = static_cast<U32>(overlay_pool_depth_);
                pool.eModId = MPP_ID_V2D;
                pool.eRemapMode = VBUF_REMAP_MODE_NOCACHE;
                overlay_pool_ = VB_CreatePool(&pool);
                if (overlay_pool_ == 0)
                {
                    throw std::runtime_error("overlay VB_CreatePool failed");
                }
            }
            if (cpu_load_panel_)
            {
                cpu_panel_frame_ = CreatePanelFrame(
                    kCpuPanelWidth, kCpuPanelHeight, cpu_panel_pool_, cpu_panel_buffer_);
                next_cpu_sample_ = {};
            }
            if (trajectory_panel_)
            {
                try
                {
                    trajectory_panel_frame_ = CreatePanelFrame(VioTrajectoryPanel::kWidth,
                        VioTrajectoryPanel::kHeight, trajectory_pool_, trajectory_buffer_);
                    const auto& planes = trajectory_panel_frame_.stVFrame;
                    trajectory_gpu_ =
                        std::make_unique<TrajectoryGles>(static_cast<int>(planes.u32Fd[0]),
                            VioTrajectoryPanel::kWidth, VioTrajectoryPanel::kHeight,
                            planes.u32PlaneStride[0], planes.u32PlaneSize[0]);
                    next_trajectory_draw_ = {};
                    RCLCPP_INFO(get_logger(), "VIO trajectory GLES renderer: %s",
                        trajectory_gpu_->Renderer().c_str());
                }
                catch (const std::exception& error)
                {
                    RCLCPP_ERROR(get_logger(), "VIO GPU trajectory unavailable: %s", error.what());
                    DestroyPanelFrame(trajectory_pool_, trajectory_buffer_);
                }
            }
            if (navigation_preview_)
            {
                for (auto& panel : navigation_panels_)
                {
                    panel.frame = CreatePanelFrame(NavigationPanelWidth(width),
                        NavigationPanelHeight(height), panel.pool, panel.buffer);
                }
                navigation_worker_ =
                    std::thread([this, width, height] { RenderNavigation(width, height); });
            }
            Require(VENC_Init(), "VENC_Init");
            venc_initialized_ = true;
            Require(MUX_Init(), "MUX_Init");
            mux_initialized_ = true;

            VencChnAttr venc{};
            venc.eCodecType = stream_codec_;
            venc.eInputPixelFormat = MPP_PIXEL_FORMAT_NV12;
            venc.u32Width = static_cast<U32>(width);
            venc.u32Height = static_cast<U32>(height);
            venc.u32Align = 1;
            venc.u32Bitrate = static_cast<U32>(bitrate_);
            venc.u32FrameRate = static_cast<U32>(fps_);
            venc.u32Gop = static_cast<U32>(gop_);
            venc.eFrameBufMode = VENC_FRAME_BUF_DMABUF_EXTERNAL;
            venc.eRcMode = VENC_RC_MODE_CBR;
            Require(VENC_CreateChn(venc_channel_, &venc), "VENC_CreateChn");
            venc_created_ = true;
            Require(VENC_EnableChn(venc_channel_), "VENC_EnableChn");
            venc_enabled_ = true;

            MuxChnAttr mux{};
            mux.eOutputType = MUX_OUTPUT_RTSP;
            mux.stStreamAttr.eCodecType = mux_codec_;
            mux.stStreamAttr.u32Width = static_cast<U32>(width);
            mux.stStreamAttr.u32Height = static_cast<U32>(height);
            mux.stStreamAttr.u32Fps = static_cast<U32>(fps_);
            mux.stStreamAttr.u32BitrateKbps = static_cast<U32>(bitrate_ / 1000);
            std::snprintf(mux.szUrl, sizeof(mux.szUrl), "%s", rtsp_url_.c_str());
            Require(MUX_CreateChn(mux_channel_, &mux), "MUX_CreateChn");
            mux_created_ = true;
            Require(MUX_StartChn(mux_channel_), "MUX_StartChn");
            mux_started_ = true;
            width_ = width;
            height_ = height;
            started_ = std::chrono::steady_clock::now();
            RCLCPP_INFO(get_logger(), "RTSP encoder initialized from input: NV12=%dx%d@%d", width_,
                height_, fps_);
        }
        catch (...)
        {
            ShutdownMpp();
            throw;
        }
    }

    VideoFrameInfo CreatePanelFrame(int width, int height, UL& pool_id, UL& buffer)
    {
        VbPoolCfg pool{};
        pool.u32BufSize = width * height * 3 / 2;
        pool.u32BufCnt = 1;
        pool.eModId = MPP_ID_V2D;
        pool.eRemapMode = VBUF_REMAP_MODE_NOCACHE;
        pool_id = VB_CreatePool(&pool);
        if (pool_id == 0)
        {
            throw std::runtime_error("panel VB_CreatePool failed");
        }
        buffer = VB_GetBuffer(pool_id, 0);
        if (buffer == 0)
        {
            throw std::runtime_error("panel VB_GetBuffer failed");
        }
        Frame layout{};
        layout.width = width;
        layout.height = height;
        layout.align = 1;
        return MakeV2dFrame(layout, buffer, pool_id);
    }

    static void DestroyPanelFrame(UL& pool_id, UL& buffer) noexcept
    {
        if (buffer != 0)
        {
            (void)VB_ReleaseBuffer(buffer);
            buffer = 0;
        }
        if (pool_id != 0)
        {
            (void)VB_DestroyPool(pool_id);
            pool_id = 0;
        }
    }

    void ShutdownMpp() noexcept
    {
        {
            std::lock_guard<std::mutex> lock(navigation_mutex_);
            navigation_stopping_ = true;
        }
        navigation_cv_.notify_one();
        if (navigation_worker_.joinable())
            navigation_worker_.join();
        for (auto& panel : navigation_panels_)
        {
            DestroyPanelFrame(panel.pool, panel.buffer);
        }
        navigation_front_.reset();
        navigation_stopping_ = false;
        if (mux_started_)
        {
            (void)MUX_StopChn(mux_channel_);
            mux_started_ = false;
        }
        if (mux_created_)
        {
            (void)MUX_DestroyChn(mux_channel_);
            mux_created_ = false;
        }
        if (venc_enabled_)
        {
            (void)VENC_DisableChn(venc_channel_);
            venc_enabled_ = false;
        }
        if (venc_created_)
        {
            (void)VENC_DestroyChn(venc_channel_);
            venc_created_ = false;
        }
        if (mux_initialized_)
        {
            (void)MUX_Exit();
            mux_initialized_ = false;
        }
        if (venc_initialized_)
        {
            (void)VENC_Exit();
            venc_initialized_ = false;
        }
        DestroyPanelFrame(cpu_panel_pool_, cpu_panel_buffer_);
        for (auto& panel : las2_panels_)
        {
            DestroyPanelFrame(panel.pool, panel.buffer);
        }
        las2_displayed_panel_.reset();
        last_las2_preview_.reset();
        trajectory_gpu_.reset();
        DestroyPanelFrame(trajectory_pool_, trajectory_buffer_);
        if (overlay_pool_ != 0)
        {
            (void)VB_DestroyPool(overlay_pool_);
            overlay_pool_ = 0;
        }
        if (vb_initialized_)
        {
            (void)VB_Exit();
            vb_initialized_ = false;
        }
        if (sys_initialized_)
        {
            (void)SYS_Exit();
            sys_initialized_ = false;
        }
        width_ = 0;
        height_ = 0;
    }

    void EnsureEncoder(const Frame& message)
    {
        int width = static_cast<int>(message.width);
        int height = static_cast<int>(message.height);
        if (bottom_left_canvas_)
        {
            if (width > requested_width_ || height > requested_height_)
            {
                throw std::runtime_error("input dimensions exceed the canvas");
            }
            width = requested_width_;
            height = requested_height_;
        }
        else if (requested_width_ != 0 &&
            (width != requested_width_ || height != requested_height_))
        {
            throw std::runtime_error("input dimensions do not match explicit encoder "
                                    "configuration");
        }
        if (venc_initialized_ && width == width_ && height == height_)
        {
            return;
        }
        if (venc_initialized_)
        {
            RCLCPP_WARN(get_logger(),
                "RTSP input resolution changed from %dx%d to %dx%d; "
                "recreating VENC/MUX and reconnecting clients",
                width_, height_, width, height);
            DrainStreams(0);
            ShutdownMpp();
        }
        InitializeMpp(width, height);
    }

    void UpdateFrameSource(const Frame& message, const rclcpp::MessageInfo& info)
    {
        FrameSource next;
        const auto& gid = info.get_rmw_message_info().publisher_gid.data;
        std::copy_n(gid, next.publisher_gid.size(), next.publisher_gid.begin());
        next.frame_index = message.frame_index;
        if (source_ && venc_initialized_ &&
            (next.publisher_gid != source_->publisher_gid ||
                next.frame_index < source_->frame_index))
        {
            // The producer can recreate a pool with the same VB handles.
            // Releasing an import does not invalidate MPP's cached DMA-BUF map.
            // Close the local MPP session before importing the new producer's frames.
            RCLCPP_INFO(
                get_logger(), "RTSP frame source restarted; refreshing MPP DMA-BUF mappings");
            DrainStreams(0);
            ShutdownMpp();
        }
        source_ = next;
    }

    void OnFrame(const Frame& message, const rclcpp::MessageInfo& info)
    {
        UpdateInputRate();
        ++received_;
        UL overlay_buffer = 0;
        try
        {
            ValidateFrame(message);
            UpdateFrameSource(message, info);
            EnsureEncoder(message);
            ImportedBuffer imported(message.token);
            VideoFrameInfo frame{};
            const auto overlay = OverlayFor();
            if (overlay)
            {
                overlay_buffer = RenderOverlay(message, imported.Get(), *overlay);
            }
            if (bottom_left_canvas_)
            {
                const Frame layout = CanvasLayout(message);
                const VideoFrameInfo source = overlay_buffer != 0
                    ? MakeV2dFrame(message, overlay_buffer, overlay_pool_)
                    : MakeV2dSource(message, imported.Get());
                const UL canvas = RenderCanvas(layout, source);
                if (overlay_buffer != 0)
                {
                    (void)VB_ReleaseBuffer(overlay_buffer);
                }
                overlay_buffer = canvas;
                frame = MakeVideoFrame(layout, canvas, overlay_pool_);
            }
            else if (overlay_buffer != 0)
            {
                frame = MakeVideoFrame(message, overlay_buffer, overlay_pool_);
            }
            else
            {
                frame = MakeVideoFrame(message, imported.Get(), static_cast<UL>(message.pool_id));
            }
            frame.stVFrame.u64PTS = RtpTimestampMicroseconds(message);

            const auto begin = std::chrono::steady_clock::now();
            const S32 result = VENC_SendFrame(venc_channel_, &frame, 0);
            const auto end = std::chrono::steady_clock::now();
            send_time_us_ +=
                std::chrono::duration_cast<std::chrono::microseconds>(end - begin).count();
            if (result != ERR_VENC_OK)
            {
                ++input_dropped_;
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000, "VENC_SendFrame failed: %d", result);
                DrainStreams(0);
                if (overlay_buffer != 0)
                {
                    (void)VB_ReleaseBuffer(overlay_buffer);
                    overlay_buffer = 0;
                }
                return;
            }
            ++submitted_;

            // Wait briefly for the stream corresponding to this frame. MPP
            // owns its own VB reference after VENC_SendFrame succeeds.
            DrainStreams(static_cast<U32>(stream_timeout_ms_));
            if (overlay_buffer != 0)
            {
                (void)VB_ReleaseBuffer(overlay_buffer);
                overlay_buffer = 0;
            }
        }
        catch (const std::exception& error)
        {
            if (overlay_buffer != 0)
            {
                (void)VB_ReleaseBuffer(overlay_buffer);
            }
            ++input_dropped_;
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 2000, "RTSP input rejected: %s", error.what());
        }

        MuxChnStat status{};
        if (mux_started_)
        {
            (void)MUX_GetChnStat(mux_channel_, &status);
        }
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "received=%" PRIu64 " submitted=%" PRIu64 " encoded=%" PRIu64 " input_drop=%" PRIu64
            " mux_drop=%" PRIu64 " overlays=%" PRIu64 " overlay_drop=%" PRIu64
            " input_fps=%.1f clients=%u"
            " bitrate=%.2fMbps send_avg=%.3fms"
            " copy_avg=%.3fms draw_avg=%.3fms"
            " las2_rx=%" PRIu64 " las2_updates=%" PRIu64,
            received_, submitted_, encoded_, input_dropped_, mux_dropped_, overlays_,
            overlay_dropped_, measured_input_fps_, status.u32ActiveClients, ElapsedBitrateMbps(),
            submitted_ == 0
                ? 0.0
                : static_cast<double>(send_time_us_) / static_cast<double>(submitted_) / 1000.0,
            overlays_ == 0 ? 0.0
                            : static_cast<double>(overlay_copy_time_us_) /
                    static_cast<double>(overlays_) / 1000.0,
            overlays_ == 0 ? 0.0
                            : static_cast<double>(overlay_draw_time_us_) /
                    static_cast<double>(overlays_) / 1000.0,
            las2_preview_received_.load(std::memory_order_relaxed), las2_preview_updates_);
    }

    void ValidateFrame(const Frame& message) const
    {
        if (message.pixel_format != MPP_PIXEL_FORMAT_NV12)
        {
            throw std::runtime_error("input pixel format is not NV12");
        }
        if (message.width == 0 || message.height == 0 || message.width > 65535U ||
            message.height > 65535U || (message.width & 1U) != 0 || (message.height & 1U) != 0)
        {
            throw std::runtime_error("NV12 dimensions must be positive, even, and fit MPP");
        }
        const std::uint64_t total_bytes =
            static_cast<std::uint64_t>(message.width) * message.height * 3U / 2U;
        if (total_bytes > std::numeric_limits<U32>::max())
        {
            throw std::runtime_error("NV12 frame is too large for MPP");
        }
        if (message.plane_num != 2 || message.plane_stride[0] < message.width ||
            message.plane_stride[1] < message.width)
        {
            throw std::runtime_error("invalid NV12 plane layout");
        }
        const std::uint64_t required_y =
            static_cast<std::uint64_t>(message.plane_stride[0]) * message.height;
        const std::uint64_t required_uv =
            static_cast<std::uint64_t>(message.plane_stride[1]) * message.height / 2U;
        if (message.plane_size[0] < required_y || message.plane_size[1] < required_uv)
        {
            throw std::runtime_error("NV12 plane buffer is too small");
        }
    }

    VideoFrameInfo MakeVideoFrame(const Frame& message, UL buffer, UL pool_id) const
    {
        void* address = nullptr;
        S32 fd = -1;
        if (VB_GetVirAddr(buffer, &address) != 0 || address == nullptr ||
            VB_GetDmaBufFd(buffer, &fd) != 0 || fd < 0)
        {
            throw std::runtime_error("failed to resolve imported DMA-BUF");
        }

        VideoFrameInfo frame{};
        frame.eFrameType = FRAME_TYPE_VENC;
        frame.eModId = MPP_ID_VENC;
        frame.ulPoolId = pool_id;
        frame.ulBufferId = buffer;
        frame.u32Idx = message.frame_index;
        frame.stVencFrameInfo.stCommFrameInfo.u32Width = message.width;
        frame.stVencFrameInfo.stCommFrameInfo.u32Height = message.height;
        frame.stVencFrameInfo.stCommFrameInfo.u32Align = message.align == 0 ? 1 : message.align;
        frame.stVencFrameInfo.stCommFrameInfo.ePixelFormat = MPP_PIXEL_FORMAT_NV12;
        frame.stVencFrameInfo.stCommFrameInfo.eCompressMode = COMPRESS_MODE_NONE;

        frame.stVFrame.u32TotalSize = message.total_size;
        frame.stVFrame.u32PlaneNum = 2;
        frame.stVFrame.u64PTS = StampMicroseconds(message.header.stamp);
        const auto base = reinterpret_cast<std::uintptr_t>(address);
        for (std::size_t plane = 0; plane < 2; ++plane)
        {
            frame.stVFrame.u32PlaneStride[plane] = message.plane_stride[plane];
            frame.stVFrame.u32PlaneSize[plane] = message.plane_size[plane];
            frame.stVFrame.u32PlaneSizeValid[plane] = message.plane_size_valid[plane];
            frame.stVFrame.u32Fd[plane] = static_cast<UL>(fd);
        }
        frame.stVFrame.ulPlaneVirAddr[0] = static_cast<UL>(base);
        frame.stVFrame.ulPlaneVirAddr[1] = static_cast<UL>(base + message.plane_size[0]);
        return frame;
    }

    std::uint64_t RtpTimestampMicroseconds(const Frame& message)
    {
        if (use_source_timestamps_)
        {
            return StampMicroseconds(message.header.stamp);
        }

        auto timestamp =
            static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch())
                    .count());
        if (timestamp <= last_rtp_timestamp_us_)
        {
            timestamp = last_rtp_timestamp_us_ + 1U;
        }
        last_rtp_timestamp_us_ = timestamp;
        return timestamp;
    }

    VideoFrameInfo MakeV2dFrame(const Frame& message, UL buffer, UL pool_id) const
    {
        void* address = nullptr;
        S32 fd = -1;
        if (VB_GetVirAddr(buffer, &address) != 0 || address == nullptr ||
            VB_GetDmaBufFd(buffer, &fd) != 0 || fd < 0)
        {
            throw std::runtime_error("failed to resolve V2D DMA-BUF");
        }

        VideoFrameInfo frame{};
        frame.eFrameType = FRAME_TYPE_COMMON;
        frame.eModId = MPP_ID_V2D;
        frame.ulPoolId = pool_id;
        frame.ulBufferId = buffer;
        frame.u32Idx = message.frame_index;
        frame.stCommFrameInfo.u32Width = message.width;
        frame.stCommFrameInfo.u32Height = message.height;
        frame.stCommFrameInfo.u32Align = message.align == 0 ? 1 : message.align;
        frame.stCommFrameInfo.ePixelFormat = MPP_PIXEL_FORMAT_NV12;
        frame.stCommFrameInfo.eCompressMode = COMPRESS_MODE_NONE;
        const U32 y_size = message.width * message.height;
        frame.stVFrame.u32TotalSize = y_size + y_size / 2U;
        frame.stVFrame.u32PlaneNum = 2;
        frame.stVFrame.u64PTS = StampMicroseconds(message.header.stamp);
        const auto base = reinterpret_cast<std::uintptr_t>(address);
        frame.stVFrame.u32PlaneStride[0] = message.width;
        frame.stVFrame.u32PlaneStride[1] = message.width;
        frame.stVFrame.u32PlaneSize[0] = y_size;
        frame.stVFrame.u32PlaneSize[1] = y_size / 2U;
        frame.stVFrame.u32PlaneSizeValid[0] = y_size;
        frame.stVFrame.u32PlaneSizeValid[1] = y_size / 2U;
        frame.stVFrame.u32Fd[0] = static_cast<UL>(fd);
        frame.stVFrame.u32Fd[1] = static_cast<UL>(fd);
        frame.stVFrame.ulPlaneVirAddr[0] = static_cast<UL>(base);
        frame.stVFrame.ulPlaneVirAddr[1] = static_cast<UL>(base + y_size);
        return frame;
    }

    VideoFrameInfo MakeV2dSource(const Frame& message, UL buffer) const
    {
        VideoFrameInfo frame = MakeV2dFrame(message, buffer, static_cast<UL>(message.pool_id));
        frame.stVFrame.u32TotalSize = message.total_size;
        const auto base = static_cast<std::uintptr_t>(frame.stVFrame.ulPlaneVirAddr[0]);
        for (std::size_t plane = 0; plane < 2; ++plane)
        {
            frame.stVFrame.u32PlaneStride[plane] = message.plane_stride[plane];
            frame.stVFrame.u32PlaneSize[plane] = message.plane_size[plane];
            frame.stVFrame.u32PlaneSizeValid[plane] = message.plane_size_valid[plane];
        }
        frame.stVFrame.ulPlaneVirAddr[1] = static_cast<UL>(base + message.plane_size[0]);
        return frame;
    }

    Frame CanvasLayout(const Frame& message) const
    {
        Frame layout = message;
        layout.width = static_cast<U32>(width_);
        layout.height = static_cast<U32>(height_);
        layout.align = 1;
        const U32 y_size = layout.width * layout.height;
        layout.total_size = y_size + y_size / 2U;
        layout.plane_stride[0] = layout.width;
        layout.plane_stride[1] = layout.width;
        layout.plane_size[0] = y_size;
        layout.plane_size[1] = y_size / 2U;
        layout.plane_size_valid = layout.plane_size;
        return layout;
    }

    void AppendCpuPanel(V2DHandle job, VideoFrameInfo& destination, U32 top_margin)
    {
        if (top_margin < kCpuPanelInset + kCpuPanelHeight)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "Canvas margin is too small for the CPU panel");
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        const bool refresh_vio = now >= next_vio_sample_;
        if (refresh_vio)
        {
            const auto frames = vio_frames_.exchange(0, std::memory_order_relaxed);
            if (frames != 0 || vio_fps_)
            {
                vio_fps_ = frames / std::chrono::duration<double>(now - vio_sample_at_).count();
            }
            vio_sample_at_ = now;
            const auto windows = (now - next_vio_sample_) / kVioSampleInterval + 1;
            next_vio_sample_ += windows * kVioSampleInterval;
        }
        const bool refresh_cpu = now >= next_cpu_sample_;
        if (refresh_cpu)
        {
            const auto ticks = ReadCpuTicks();
            cpu_load_ = CalculateCpuLoad(previous_cpu_ticks_, ticks);
            previous_cpu_ticks_ = ticks;
            next_cpu_sample_ = now + kCpuSampleInterval;
        }
        if (refresh_cpu || refresh_vio)
        {
            const auto& plane = cpu_panel_frame_.stVFrame;
            DmaBufCpuWrite write(static_cast<int>(plane.u32Fd[0]));
            auto* pixels = reinterpret_cast<std::uint8_t*>(plane.ulPlaneVirAddr[0]);
            DrawCpuLoadPanel(pixels, cpu_load_, vio_fps_);
            write.Finish();
        }
        V2DArea source{0, 0, kCpuPanelWidth, kCpuPanelHeight};
        V2DArea target{kCpuPanelInset, kCpuPanelInset, kCpuPanelWidth, kCpuPanelHeight};
        Require(V2D_AddBitblitTask(
                    job, &cpu_panel_frame_, &source, &destination, &target, V2D_CSC_MODE_BUTT),
            "CPU panel V2D_AddBitblitTask");
    }

    U32 Las2PanelY() const
    {
        return cpu_load_panel_ ? kCpuPanelInset + kCpuPanelHeight + kLas2PanelGap : kCpuPanelInset;
    }

    void UpdateLas2Panel(U32 input_width, U32 top_margin)
    {
        const U32 x = kCpuPanelInset;
        const U32 band_top = Las2PanelY();
        if (top_margin <= band_top + kLas2PanelGap || input_width <= x + kLas2PanelGap)
        {
            return;
        }

        Frame::ConstSharedPtr message;
        {
            std::lock_guard<std::mutex> lock(las2_preview_mutex_);
            message = latest_las2_preview_;
        }
        if (!message || message == last_las2_preview_)
        {
            return;
        }
        last_las2_preview_ = message;

        V2DHandle job = 0;
        try
        {
            ValidateFrame(*message);
            if ((message->width & 3U) != 0 ||
                static_cast<std::uint64_t>(message->plane_size[0]) + message->plane_size[1] >
                    message->total_size)
            {
                throw std::runtime_error("invalid side-by-side LAS2 preview");
            }

            const U32 source_width = message->width / 2U;
            const U32 source_height = message->height;
            // In the navigation layout the left column is as wide as the inset camera.
            const U32 available_width = navigation_panel_enabled_
                ? std::min(input_width, static_cast<U32>(kNavigationCameraWidth))
                : input_width;
            const U32 max_width = available_width - x - kLas2PanelGap;
            const U32 height_from_width = max_width * source_height / source_width;
            const U32 height = std::min({source_height, top_margin - band_top - kLas2PanelGap,
                                    height_from_width}) &
                ~15U;
            const U32 width = (source_width * height / source_height) & ~1U;
            if (height == 0 || width == 0)
            {
                return;
            }
            // Centre the panel in the free band above the camera, left aligned.
            // V2D tears a blit whose target row is not a multiple of 16.
            const U32 y = navigation_panel_enabled_
                ? (band_top + (top_margin - kLas2PanelGap - band_top - height) / 2U) & ~15U
                : band_top;
            las2_panel_top_ = y;

            // Borrow the GPU result only until the crop and scale finish. Keep
            // the last complete panel in a private buffer across preview gaps.
            ImportedBuffer buffer(message->token);
            const auto source_frame = MakeV2dSource(*message, buffer.Get());
            const std::size_t next = las2_displayed_panel_ ? 1U - *las2_displayed_panel_ : 0U;
            auto& panel = las2_panels_[next];
            const auto& size = panel.frame.stCommFrameInfo;
            if (panel.buffer == 0 || size.u32Width != width || size.u32Height != height)
            {
                DestroyPanelFrame(panel.pool, panel.buffer);
                try
                {
                    panel.frame = CreatePanelFrame(width, height, panel.pool, panel.buffer);
                }
                catch (...)
                {
                    DestroyPanelFrame(panel.pool, panel.buffer);
                    throw;
                }
            }

            V2DArea source{static_cast<U16>(source_width), 0, static_cast<U16>(source_width),
                static_cast<U16>(source_height)};
            V2DArea target{0, 0, static_cast<U16>(width), static_cast<U16>(height)};
            Require(V2D_BeginJob(&job), "LAS2 disparity V2D_BeginJob");
            Require(V2D_AddBitblitTask(
                        job, &source_frame, &source, &panel.frame, &target, V2D_CSC_MODE_BUTT),
                "LAS2 disparity crop/scale");
            const auto result = V2D_EndJob(job);
            job = 0;
            Require(result, "LAS2 disparity V2D_EndJob");
            las2_displayed_panel_ = next;
            ++las2_preview_updates_;
            RCLCPP_INFO_ONCE(get_logger(), "LAS2 disparity panel: %ux%u at (%u,%u), source %ux%u",
                width, height, x, y, source_width, source_height);
        }
        catch (const std::exception& error)
        {
            if (job != 0)
            {
                (void)V2D_CancelJob(job);
            }
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000, "LAS2 preview update failed: %s", error.what());
        }
    }

    void AppendLas2Panel(
        V2DHandle job, VideoFrameInfo& destination, U32 input_width, U32 top_margin)
    {
        if (!las2_displayed_panel_)
        {
            return;
        }
        const auto& panel = las2_panels_[*las2_displayed_panel_].frame;
        const auto& size = panel.stCommFrameInfo;
        const U32 x = kCpuPanelInset;
        const U32 y = las2_panel_top_ != 0 ? las2_panel_top_ : Las2PanelY();
        if (x + size.u32Width > input_width || y + size.u32Height > top_margin)
        {
            return;
        }
        const auto width = static_cast<U16>(size.u32Width);
        const auto height = static_cast<U16>(size.u32Height);
        V2DArea source{0, 0, width, height};
        V2DArea target{static_cast<U16>(x), static_cast<U16>(y), width, height};
        const auto result =
            V2D_AddBitblitTask(job, &panel, &source, &destination, &target, V2D_CSC_MODE_BUTT);
        if (result != 0)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000, "LAS2 disparity V2D task failed: %d", result);
        }
    }

    static int TrajectoryPanelX(int canvas_width)
    {
        return (canvas_width - VioTrajectoryPanel::kWidth - 16) & ~15;
    }

    static int NavigationPanelWidth(int canvas_width)
    {
        return (canvas_width - kNavigationPanelX - kNavigationPanelInset) & ~15;
    }

    static int NavigationPanelHeight(int canvas_height)
    {
        return (canvas_height - 2 * kNavigationPanelInset) & ~15;
    }

    void RenderNavigation(int canvas_width, int canvas_height)
    {
        try
        {
            const int width = NavigationPanelWidth(canvas_width);
            const int height = NavigationPanelHeight(canvas_height);
            std::array<std::unique_ptr<TrajectoryGles>, 2> renderers;
            for (std::size_t index = 0; index < renderers.size(); ++index)
            {
                const auto& planes = navigation_panels_[index].frame.stVFrame;
                renderers[index] =
                    std::make_unique<TrajectoryGles>(static_cast<int>(planes.u32Fd[0]), width,
                        height, planes.u32PlaneStride[0], planes.u32PlaneSize[0]);
            }
            RCLCPP_INFO(
                get_logger(), "Navigation GLES renderer: %s", renderers[0]->Renderer().c_str());
            std::array<std::uint64_t, 2> map_revisions{}, live_revisions{};
            TrajectoryMesh mesh;
            std::size_t back = 0;
            for (;;)
            {
                const auto now = NavigationPreview::Clock::now();
                if (trajectory_touch_)
                {
                    trajectory_touch_->Receive(canvas_width, canvas_height, kNavigationPanelX,
                        kNavigationPanelInset, width, height, now);
                }
                auto display = navigation_preview_->Sample(width, height,
                    trajectory_touch_ ? trajectory_touch_->View() : TrajectoryView{}, now);
                if (map_revisions[back] != display.map_revision)
                {
                    renderers[back]->SetStaticPoints(*display.map_xyz);
                    map_revisions[back] = display.map_revision;
                }
                if (live_revisions[back] == display.live_revision)
                {
                    display.clouds.live_points = nullptr;
                }
                mesh.Clear();
                navigation_preview_->DrawPath(mesh, display, width, height);
                DrawNavigationLabels(mesh, display, width, height);
                renderers[back]->Draw(mesh, {27, 128, 128}, &display.clouds);
                live_revisions[back] = display.live_revision;
                std::unique_lock<std::mutex> lock(navigation_mutex_);
                navigation_front_ = back;
                back = 1 - back;
                if (navigation_cv_.wait_until(lock, now + kNavigationDrawInterval,
                        [this] { return navigation_stopping_; }))
                {
                    break;
                }
            }
        }
        catch (const std::exception& error)
        {
            RCLCPP_ERROR(get_logger(), "Navigation panel unavailable: %s", error.what());
        }
    }

    void DrawNavigationLabels(TrajectoryMesh& mesh, const NavigationPreview::Display& display,
        int width, int height) const
    {
        constexpr YuvColor kWhite{231, 128, 128};
        constexpr YuvColor kLive{213, 91, 93};
        constexpr YuvColor kBase{222, 60, 163};
        constexpr YuvColor kMuted{158, 128, 128};
        const auto text = [&](int x, int y, const char* value, int scale, YuvColor color)
        {
            DrawTextPixels(width, height, x, y, value, scale,
                [&](int px, int py) { mesh.Rectangle(px, py, scale, scale, color); });
        };
        mesh.Rectangle(0, 0, width, 66, {36, 128, 128});
        text(16, 12, "NAVIGATION MAP", 3, kWhite);
        const char* status = "";
        if (display.state == NavigationPreview::State::kUnlocalized)
            status = "UNLOCALIZED";
        if (display.state == NavigationPreview::State::kStale)
            status = "STALE";
        if (display.state == NavigationPreview::State::kLocalized)
        {
            status = "LOCALIZED";
        }
        text(width - 208, 16, status, 2, display.map_from_base ? kBase : kMuted);
        char label[96];
        if (display.map_from_base)
        {
            const auto& pose = *display.map_from_base;
            const auto p = pose.translation();
            const double yaw = std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
            constexpr double kDegreesPerRad = 57.29577951308232;
            std::snprintf(label, sizeof(label),
                "MAP BASE LINK   X %.2f  Y %.2f  Z %.2f M   YAW %.0f DEG", p.x(), p.y(), p.z(),
                yaw * kDegreesPerRad);
            text(16, 43, label, 2, kWhite);
        }
        mesh.Rectangle(0, height - 34, width, 34, {36, 128, 128});
        if (display.clouds.show_map)
        {
            std::snprintf(label, sizeof(label), "MAP %zu POINTS", display.map_points);
            text(16, height - 24, label, 2, kWhite);
        }
        if (display.clouds.show_live)
        {
            std::snprintf(label, sizeof(label), "LOCAL MAP %zu POINTS", display.live_points);
            text(258, height - 24, label, 2, kLive);
        }
    }

    void AppendNavigationPanel(V2DHandle job, VideoFrameInfo& destination)
    {
        if (!navigation_front_)
            return;
        const auto width = static_cast<U16>(NavigationPanelWidth(width_));
        const auto height = static_cast<U16>(NavigationPanelHeight(height_));
        V2DArea source{0, 0, width, height};
        V2DArea target{kNavigationPanelX, kNavigationPanelInset, width, height};
        Require(V2D_AddBitblitTask(job, &navigation_panels_[*navigation_front_].frame, &source,
                    &destination, &target, V2D_CSC_MODE_BUTT),
            "navigation GLES panel blit");
    }

    static int TrajectoryPanelY(int canvas_height)
    {
        return (canvas_height - VioTrajectoryPanel::kHeight) & ~15;
    }

    void AppendTrajectoryPanel(V2DHandle job, VideoFrameInfo& destination, U32 input_width)
    {
        constexpr int kWidth = VioTrajectoryPanel::kWidth;
        constexpr int kHeight = VioTrajectoryPanel::kHeight;
        const int x = TrajectoryPanelX(width_);
        const int y = TrajectoryPanelY(height_);
        if (input_width > static_cast<U32>(x))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Canvas right margin is too small for the VIO trajectory");
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        if (trajectory_touch_)
        {
            trajectory_touch_->Receive(width_, height_, x, y, kWidth, kHeight, now);
        }
        if (now >= next_trajectory_draw_)
        {
            constexpr YuvColor kBackground{32, 132, 123};
            constexpr YuvColor kBorder{59, 135, 120};
            constexpr YuvColor kBright{220, 132, 121};
            constexpr YuvColor kMuted{147, 137, 117};
            auto& mesh = trajectory_mesh_;
            mesh.Clear();
            const auto status = trajectory_panel_->Draw(
                mesh, now, trajectory_touch_ ? trajectory_touch_->View() : TrajectoryView{});
            const auto text = [&](int x, int y, const char* value, int scale, YuvColor color)
            {
                DrawTextPixels(kWidth, kHeight, x, y, value, scale, [&](int pixel_x, int pixel_y)
                    { mesh.Rectangle(pixel_x, pixel_y, scale, scale, color); });
            };
            text(20, 14, "VIO TRAJECTORY", 3, kBright);
            mesh.Rectangle(20, 64, kWidth - 40, 2, kBorder);
            if (status.yaw_deg)
            {
                char yaw[24];
                std::snprintf(yaw, sizeof(yaw), "YAW %d DEG", *status.yaw_deg);
                text(436, 18, yaw, 2, status.stale ? kMuted : kBright);
                text(20, 44, status.stale ? "LAST POSE" : "GRID 1 M", 2, kMuted);
            }
            else
            {
                text(170, 190, "WAITING FOR VIO", 3, kMuted);
            }
            trajectory_gpu_->Draw(mesh, kBackground);
            next_trajectory_draw_ = now + kTrajectoryDrawInterval;
        }
        V2DArea source{0, 0, kWidth, kHeight};
        V2DArea target{static_cast<U16>(x), static_cast<U16>(y), kWidth, kHeight};
        Require(V2D_AddBitblitTask(job, &trajectory_panel_frame_, &source, &destination, &target,
                    V2D_CSC_MODE_BUTT),
            "VIO trajectory V2D_AddBitblitTask");
    }

    UL RenderCanvas(const Frame& layout, const VideoFrameInfo& source)
    {
        const UL output = VB_GetBuffer(overlay_pool_, 0);
        if (output == 0)
        {
            throw std::runtime_error("canvas VB_GetBuffer failed");
        }

        V2DHandle job = 0;
        try
        {
            const auto begin = std::chrono::steady_clock::now();
            auto destination = MakeV2dFrame(layout, output, overlay_pool_);
            const auto& content = source.stCommFrameInfo;
            const auto camera_width =
                static_cast<U16>(std::min<U32>(content.u32Width, kNavigationCameraWidth));
            const auto camera_height =
                static_cast<U16>((camera_width * content.u32Height / content.u32Width) & ~1U);
            const U32 camera_y = (layout.height - camera_height) & ~15U;
            const auto top_margin =
                navigation_panel_enabled_ ? camera_y : layout.height - content.u32Height;
            if (!las2_preview_topic_.empty())
            {
                UpdateLas2Panel(content.u32Width, top_margin);
            }
            V2DFillColor black{0x00808010U, V2D_COLOR_FORMAT_NV12};
            std::unique_lock<std::mutex> navigation_lock(navigation_mutex_, std::defer_lock);
            Require(V2D_BeginJob(&job), "V2D_BeginJob");
            if (navigation_panel_enabled_)
            {
                V2DArea canvas{
                    0, 0, static_cast<U16>(layout.width), static_cast<U16>(layout.height)};
                V2DArea input{
                    0, 0, static_cast<U16>(content.u32Width), static_cast<U16>(content.u32Height)};
                V2DArea camera{
                    kNavigationPanelInset, static_cast<U16>(camera_y), camera_width, camera_height};
                Require(
                    V2D_AddFillTask(job, &destination, &canvas, &black), "navigation canvas fill");
                Require(V2D_AddBitblitTask(
                            job, &source, &input, &destination, &camera, V2D_CSC_MODE_BUTT),
                    "navigation camera scale");
                // Keep the front DMA-BUF owned until the V2D read completes.
                if (navigation_lock.try_lock())
                    AppendNavigationPanel(job, destination);
            }
            else
            {
                Require(V2D_BorderFill(job, &source, &destination, top_margin, 0, 0,
                            layout.width - content.u32Width, &black),
                    "V2D_BorderFill");
            }
            if (cpu_load_panel_)
            {
                AppendCpuPanel(job, destination, top_margin);
            }
            if (!las2_preview_topic_.empty())
            {
                AppendLas2Panel(job, destination, content.u32Width, top_margin);
            }
            if (trajectory_gpu_)
            {
                AppendTrajectoryPanel(job, destination, content.u32Width);
            }
            const auto result = V2D_EndJob(job);
            job = 0;
            Require(result, "V2D_EndJob");
            overlay_copy_time_us_ += std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - begin)
                                        .count();
            ++overlays_;
            return output;
        }
        catch (...)
        {
            if (job != 0)
                (void)V2D_CancelJob(job);
            (void)VB_ReleaseBuffer(output);
            throw;
        }
    }

    void OnFeatures(const Features::ConstSharedPtr message)
    {
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(features_mutex_);
        latest_features_ = FeatureSnapshot{*message, now};
    }

    void UpdateInputRate()
    {
        const auto now = std::chrono::steady_clock::now();
        input_times_.push_back(now);
        const auto window_begin = now - std::chrono::seconds(1);
        while (!input_times_.empty() && input_times_.front() < window_begin)
        {
            input_times_.pop_front();
        }
        if (input_times_.size() < 2)
            return;

        const double elapsed =
            std::chrono::duration<double>(input_times_.back() - input_times_.front()).count();
        if (elapsed <= 0.0)
            return;
        measured_input_fps_ = static_cast<double>(input_times_.size() - 1) / elapsed;
        if (elapsed < 0.5)
            return;

        const double relative_error =
            std::abs(measured_input_fps_ - static_cast<double>(fps_)) / static_cast<double>(fps_);
        if (relative_error > 0.2)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "configured fps=%d differs from measured input=%.1f; "
                "frames are not duplicated and GOP is frame-count based",
                fps_, measured_input_fps_);
        }
    }

    std::optional<Features> OverlayFor() const
    {
        if (!feature_overlay_enabled_)
        {
            return std::nullopt;
        }
        std::lock_guard<std::mutex> lock(features_mutex_);
        const auto now = std::chrono::steady_clock::now();
        if (latest_features_ &&
            now - latest_features_->received_at <= std::chrono::milliseconds(max_feature_age_ms_))
        {
            return latest_features_->message;
        }
        return std::nullopt;
    }

    UL RenderOverlay(const Frame& message, UL source_buffer, const Features& features)
    {
        const int width = static_cast<int>(message.width);
        const int height = static_cast<int>(message.height);
        const UL output = VB_GetBuffer(overlay_pool_, 0);
        if (output == 0)
        {
            ++overlay_dropped_;
            return 0;
        }

        V2DHandle job = 0;
        if (V2D_BeginJob(&job) != 0)
        {
            (void)VB_ReleaseBuffer(output);
            ++overlay_dropped_;
            return 0;
        }
        try
        {
            const auto copy_begin = std::chrono::steady_clock::now();
            VideoFrameInfo source = MakeV2dSource(message, source_buffer);
            VideoFrameInfo destination = MakeV2dFrame(message, output, overlay_pool_);
            V2DArea full{0, 0, static_cast<U16>(message.width), static_cast<U16>(message.height)};
            S32 result =
                V2D_AddBitblitTask(job, &source, &full, &destination, &full, V2D_CSC_MODE_BUTT);
            if (result != 0)
            {
                throw std::runtime_error("V2D overlay copy failed: " + std::to_string(result));
            }
            result = V2D_EndJob(job);
            job = 0;
            if (result != 0)
            {
                throw std::runtime_error("V2D overlay copy job failed: " + std::to_string(result));
            }
            const auto copy_end = std::chrono::steady_clock::now();

            void* output_address = nullptr;
            S32 output_fd = -1;
            if (VB_GetVirAddr(output, &output_address) != 0 || output_address == nullptr ||
                VB_GetDmaBufFd(output, &output_fd) != 0 || output_fd < 0)
            {
                throw std::runtime_error("failed to map overlay output buffer");
            }
            DmaBufCpuWrite cpu_write(output_fd);
            auto* nv12 = static_cast<std::uint8_t*>(output_address);
            const auto draw_begin = std::chrono::steady_clock::now();
            {
                const float scale_x = features.image_width == 0
                    ? 1.0F
                    : static_cast<float>(message.width) / static_cast<float>(features.image_width);
                const float scale_y = features.image_height == 0
                    ? 1.0F
                    : static_cast<float>(message.height) /
                        static_cast<float>(features.image_height);
                const std::size_t count =
                    std::min(features.points.size(), static_cast<std::size_t>(max_feature_points_));
                for (std::size_t index = 0; index < count; ++index)
                {
                    const auto& point = features.points[index];
                    const int x = std::clamp(static_cast<int>(point.x * scale_x), 0, width - 1);
                    const int y = std::clamp(static_cast<int>(point.y * scale_y), 0, height - 1);
                    DrawNv12Point(nv12, width, height, x, y, feature_radius_,
                        static_cast<std::uint32_t>(overlay_color_yuv_));
                }
            }
            // Close the DMA-BUF CPU-access window before VENC reads it.
            // This is required even for a NOCACHE pool because the DMA heap
            // controls cache ownership through DMA_BUF_IOCTL_SYNC.
            cpu_write.Finish();
            const auto draw_end = std::chrono::steady_clock::now();
            overlay_copy_time_us_ +=
                std::chrono::duration_cast<std::chrono::microseconds>(copy_end - copy_begin)
                    .count();
            overlay_draw_time_us_ +=
                std::chrono::duration_cast<std::chrono::microseconds>(draw_end - draw_begin)
                    .count();
            ++overlays_;
            return output;
        }
        catch (const std::exception& error)
        {
            if (job != 0)
                (void)V2D_CancelJob(job);
            (void)VB_ReleaseBuffer(output);
            ++overlay_dropped_;
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 2000, "overlay skipped: %s", error.what());
            return 0;
        }
    }

    void DrainStreams(U32 first_timeout_ms) noexcept
    {
        if (!venc_initialized_ || !venc_enabled_)
            return;
        U32 timeout = first_timeout_ms;
        for (;;)
        {
            StreamBufferInfo stream{};
            const S32 result = VENC_GetStream(venc_channel_, &stream, timeout);
            timeout = 0;
            if (result == ERR_VENC_NO_STREAM || result == ERR_VENC_TIMEOUT ||
                result == ERR_VENC_EOS)
            {
                return;
            }
            if (result != ERR_VENC_OK)
            {
                RCLCPP_ERROR_THROTTLE(
                    get_logger(), *get_clock(), 2000, "VENC_GetStream failed: %d", result);
                return;
            }

            MuxPacket packet{};
            packet.pu8Data = stream.pu8Addr;
            packet.u32Size = stream.u32Size;
            packet.bKeyFrame = stream.bKeyFrame;
            packet.eCodecType = mux_codec_;
            packet.u64PTS = stream.u64PTS;
            const S32 mux_result = MUX_SendPacket(mux_channel_, &packet);
            if (mux_result != ERR_MUX_OK)
            {
                ++mux_dropped_;
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000, "MUX_SendPacket failed: %d", mux_result);
            }
            else
            {
                ++encoded_;
                encoded_bytes_ += stream.u32Size;
            }
            (void)VENC_ReleaseStream(venc_channel_, &stream);
        }
    }

    double ElapsedBitrateMbps() const
    {
        const auto elapsed =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
        if (elapsed <= 0.0)
            return 0.0;
        return static_cast<double>(encoded_bytes_) * 8.0 / elapsed / 1000000.0;
    }

    static void Require(S32 result, const char* operation)
    {
        if (result != 0)
        {
            throw std::runtime_error(std::string(operation) + " failed: " + std::to_string(result));
        }
    }

    std::string input_topic_;
    std::string codec_name_;
    std::string rtsp_url_;
    std::string rtp_timestamp_source_;
    std::string feature_topic_;
    std::string vio_tracking_mode_topic_;
    std::string las2_preview_topic_;
    std::string trajectory_pose_topic_;
    std::string trajectory_gravity_topic_;
    std::string trajectory_touch_socket_;
    std::vector<double> base_from_left_translation_;
    std::vector<double> base_from_left_rotation_;
    int requested_width_{0};
    int requested_height_{0};
    bool bottom_left_canvas_{false};
    bool cpu_load_panel_{false};
    bool vio_trajectory_panel_enabled_{false};
    bool navigation_panel_enabled_{false};
    int width_{0};
    int height_{0};
    int fps_{0};
    int bitrate_{0};
    int gop_{0};
    int venc_channel_{0};
    int mux_channel_{0};
    int stream_timeout_ms_{20};
    bool feature_overlay_enabled_{false};
    int max_feature_age_ms_{1000};
    int max_feature_points_{450};
    int feature_radius_{2};
    int overlay_color_yuv_{0x00FF4C52};
    int overlay_pool_depth_{3};
    MppStreamCodecType stream_codec_{MPP_STREAM_CODEC_H264};
    MuxCodecType mux_codec_{MUX_CODEC_H264};

    bool sys_initialized_{false};
    bool vb_initialized_{false};
    bool venc_initialized_{false};
    bool mux_initialized_{false};
    bool venc_created_{false};
    bool venc_enabled_{false};
    bool mux_created_{false};
    bool mux_started_{false};
    bool use_source_timestamps_{false};
    UL overlay_pool_{0};
    UL cpu_panel_pool_{0};
    UL cpu_panel_buffer_{0};
    VideoFrameInfo cpu_panel_frame_{};
    CpuTickSnapshot previous_cpu_ticks_{};
    CpuLoad cpu_load_{};
    std::chrono::steady_clock::time_point next_cpu_sample_{};
    std::chrono::steady_clock::time_point vio_sample_at_{};
    std::chrono::steady_clock::time_point next_vio_sample_{};
    std::atomic<std::uint32_t> vio_frames_{0};
    std::optional<double> vio_fps_;

    struct Las2PanelBuffer
    {
        UL pool{0};
        UL buffer{0};
        VideoFrameInfo frame{};
    };

    std::mutex las2_preview_mutex_;
    Frame::ConstSharedPtr latest_las2_preview_;
    Frame::ConstSharedPtr last_las2_preview_;
    std::array<Las2PanelBuffer, 2> las2_panels_{};
    std::array<Las2PanelBuffer, 2> navigation_panels_{};
    std::shared_ptr<NavigationPreview> navigation_preview_;
    std::thread navigation_worker_;
    std::mutex navigation_mutex_;
    std::condition_variable navigation_cv_;
    bool navigation_stopping_{false};
    std::optional<std::size_t> navigation_front_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr navigation_tf_subscription_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr navigation_static_tf_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr navigation_map_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr navigation_live_subscription_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr navigation_state_subscription_;
    std::optional<std::size_t> las2_displayed_panel_;
    U32 las2_panel_top_ = 0;
    std::atomic<std::uint64_t> las2_preview_received_{0};
    std::uint64_t las2_preview_updates_{0};
    std::shared_ptr<VioTrajectoryPanel> trajectory_panel_;
    std::unique_ptr<TrajectoryTouch> trajectory_touch_;
    std::unique_ptr<TrajectoryGles> trajectory_gpu_;
    TrajectoryMesh trajectory_mesh_;
    std::optional<std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>> trajectory_publisher_gid_;
    UL trajectory_pool_{0};
    UL trajectory_buffer_{0};
    VideoFrameInfo trajectory_panel_frame_{};
    std::chrono::steady_clock::time_point next_trajectory_draw_{};
    std::uint64_t last_rtp_timestamp_us_{0};
    std::optional<FrameSource> source_;

    std::uint64_t received_{0};
    std::uint64_t submitted_{0};
    std::uint64_t encoded_{0};
    std::uint64_t input_dropped_{0};
    std::uint64_t mux_dropped_{0};
    std::uint64_t overlays_{0};
    std::uint64_t overlay_dropped_{0};
    std::uint64_t encoded_bytes_{0};
    std::int64_t send_time_us_{0};
    std::int64_t overlay_copy_time_us_{0};
    std::int64_t overlay_draw_time_us_{0};
    std::chrono::steady_clock::time_point started_{std::chrono::steady_clock::now()};
    rclcpp::Subscription<Frame>::SharedPtr subscription_;
    rclcpp::Subscription<Frame>::SharedPtr las2_preview_subscription_;
    rclcpp::Subscription<Features>::SharedPtr feature_subscription_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr vio_status_subscription_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr trajectory_pose_subscription_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr
        trajectory_gravity_subscription_;
    rclcpp::CallbackGroup::SharedPtr frame_callback_group_;
    rclcpp::CallbackGroup::SharedPtr las2_preview_callback_group_;
    rclcpp::CallbackGroup::SharedPtr feature_callback_group_;
    mutable std::mutex features_mutex_;
    std::optional<FeatureSnapshot> latest_features_;
    std::deque<std::chrono::steady_clock::time_point> input_times_;
    double measured_input_fps_{0.0};
};

}  // namespace rtsp_preview

RCLCPP_COMPONENTS_REGISTER_NODE(rtsp_preview::RtspPreviewNode)
