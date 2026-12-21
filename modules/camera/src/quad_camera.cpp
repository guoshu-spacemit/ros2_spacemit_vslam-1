// Construct four-view capture and retain frame-buffer leases.

#include "quad_capture.h"

#include <stdexcept>

namespace camera_sdk
{

const char* GetQuadPositionName(QuadPosition position) noexcept
{
    switch (position)
    {
    case QuadPosition::kFrontLeft:
        return "front_left";
    case QuadPosition::kFrontRight:
        return "front_right";
    case QuadPosition::kRearRight:
        return "rear_right";
    case QuadPosition::kRearLeft:
        return "rear_left";
    }
    return "unknown";
}

const char* quad_position_name(QuadPosition position) noexcept
{
    return GetQuadPositionName(position);
}

std::array<QuadView, 4> MakeQuadViews(
    std::uint32_t width, std::uint32_t height, const std::array<QuadPosition, 4>& positions)
{
    if (width == 0 || height == 0 || width % 2 || height % 8)
        throw std::invalid_argument("quad layout needs even width and height divisible by eight");
    unsigned mask = 0;
    std::array<QuadView, 4> views{};
    for (std::size_t i = 0; i < views.size(); ++i)
    {
        const auto position = static_cast<unsigned>(positions[i]);
        if (position >= 4 || (mask & (1U << position)))
            throw std::invalid_argument("quad positions must contain each physical position once");
        mask |= 1U << position;
        views[i] = {static_cast<std::uint32_t>(i), positions[i], 0,
            static_cast<std::uint32_t>(i) * (height / 4), width, height / 4};
    }
    return views;
}

std::array<QuadView, 4> make_quad_views(
    std::uint32_t width, std::uint32_t height, const std::array<QuadPosition, 4>& positions)
{
    return MakeQuadViews(width, height, positions);
}

QuadFrame::QuadFrame() noexcept = default;
QuadFrame::~QuadFrame() = default;
QuadFrame::QuadFrame(QuadFrame&&) noexcept = default;
QuadFrame& QuadFrame::operator=(QuadFrame&&) noexcept = default;

QuadFrame::QuadFrame(std::unique_ptr<detail::QuadFrameState> state) noexcept
    : state_(std::move(state))
{
}

QuadFrame::operator bool() const noexcept
{
    return static_cast<bool>(state_);
}

const QuadImage& QuadFrame::GetImage() const
{
    if (!state_)
        throw std::logic_error("empty quad frame");
    return state_->image;
}

const QuadImage& QuadFrame::image() const
{
    return GetImage();
}

const std::array<QuadView, 4>& QuadFrame::GetViews() const
{
    if (!state_)
        throw std::logic_error("empty quad frame");
    return state_->views;
}

const std::array<QuadView, 4>& QuadFrame::views() const
{
    return GetViews();
}

const QuadFrameMetadata& QuadFrame::GetMetadata() const
{
    if (!state_)
        throw std::logic_error("empty quad frame");
    return state_->metadata;
}

const QuadFrameMetadata& QuadFrame::metadata() const
{
    return GetMetadata();
}

QuadCamera::QuadCamera(QuadCameraConfig config)
{
    [[maybe_unused]] const auto views =
        MakeQuadViews(config.width, config.height, config.positions);
    if (config.device.empty() || config.fps == 0 || config.queue_depth < 2 ||
        config.queue_depth > 32 || config.mpp_device_id < 0)
        throw std::invalid_argument(
            "quad camera requires device, FPS, 2-32 buffers and a nonnegative MPP ID");
    if (config.backend == QuadCaptureBackend::kPlatformDefault)
    {
#ifdef CAMERA_SDK_WITH_MPP
        config.backend = QuadCaptureBackend::mpp_nv12;
#else
        config.backend = QuadCaptureBackend::kV4l2Mjpeg;
#endif
    }
    config.decoder_input_pool.Validate();
    if (config.decoder_input_pool.enabled && config.backend != QuadCaptureBackend::kMppNv12)
        throw std::invalid_argument("decoder input pool requires the MPP NV12 backend");
    switch (config.backend)
    {
    case QuadCaptureBackend::kV4l2Mjpeg:
#ifdef CAMERA_SDK_WITH_V4L2
        capture_ = detail::MakeV4l2QuadCapture(std::move(config), views);
#else
        throw std::runtime_error("camera_sdk was built without CAMERA_SDK_WITH_V4L2");
#endif
        break;
    case QuadCaptureBackend::kMppNv12:
#ifdef CAMERA_SDK_WITH_MPP
        capture_ = detail::MakeMppQuadCapture(std::move(config), views);
#else
        throw std::runtime_error("camera_sdk was built without CAMERA_SDK_WITH_MPP");
#endif
        break;
    default:
        throw std::invalid_argument("unsupported quad backend");
    }
}

QuadCamera::~QuadCamera() = default;
QuadCamera::QuadCamera(QuadCamera&&) noexcept = default;
QuadCamera& QuadCamera::operator=(QuadCamera&&) noexcept = default;

QuadFrame QuadCamera::GetFrame(int timeout_ms)
{
    if (!capture_)
        throw std::logic_error("empty quad camera");
    if (timeout_ms < 0)
        throw std::invalid_argument("negative quad capture timeout");
    return QuadFrame(capture_->GetFrame(timeout_ms));
}

QuadFrame QuadCamera::get_frame(int timeout_ms)
{
    return GetFrame(timeout_ms);
}

const QuadCameraConfig& QuadCamera::GetConfig() const
{
    if (!capture_)
        throw std::logic_error("empty quad camera");
    return capture_->GetConfig();
}

const QuadCameraConfig& QuadCamera::config() const
{
    return GetConfig();
}

QuadCaptureStats QuadCamera::GetStats() const
{
    if (!capture_)
        throw std::logic_error("empty quad camera");
    return capture_->GetStats();
}

QuadCaptureStats QuadCamera::stats() const
{
    return GetStats();
}

}  // namespace camera_sdk
