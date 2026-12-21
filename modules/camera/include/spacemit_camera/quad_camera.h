/**
 * @file quad_camera.h
 * @brief Four-camera capture buffers, metadata, and frame ownership.
 * SPDX-License-Identifier: Apache-2.0
 */
// Preserve the namespace-qualified SDK guard across consumer include trees.
// NOLINTNEXTLINE(build/header_guard)
#ifndef SPACEMIT_CAMERA_QUAD_CAMERA_H_
// NOLINTNEXTLINE(build/header_guard)
#define SPACEMIT_CAMERA_QUAD_CAMERA_H_

#include "spacemit_camera/decoder_input_pool_config.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace camera_sdk
{

/// Physical position, independent of the slot in the vertically packed image.
enum class QuadPosition
{
    kFrontLeft,
    kFrontRight,
    kRearRight,
    kRearLeft,
    // Source compatibility for existing camera configurations.
    front_left = kFrontLeft,
    front_right = kFrontRight,
    rear_right = kRearRight,
    rear_left = kRearLeft
};
/// Return a static position label, or "unknown" for a value outside QuadPosition.
const char* GetQuadPositionName(QuadPosition position) noexcept;
/// Compatibility entry point for existing camera consumers. Use GetQuadPositionName().
const char* quad_position_name(QuadPosition position) noexcept;

/// The platform default selects MPP NV12 in MPP builds and V4L2 MJPEG otherwise.
enum class QuadCaptureBackend
{
    kPlatformDefault,
    kV4l2Mjpeg,
    kMppNv12,
    // Source compatibility for existing camera configurations.
    platform_default = kPlatformDefault,
    v4l2_mjpeg = kV4l2Mjpeg,
    mpp_nv12 = kMppNv12
};
/// Payload representation of the entire packed image.
enum class QuadPixelFormat
{
    kMjpeg,
    kNv12,
    // Source compatibility for existing camera configurations.
    mjpeg = kMjpeg,
    nv12 = kNv12
};
/// Clock domain of source_timestamp_us. Check the domain before comparing timestamps.
enum class QuadClock
{
    kUnknown,
    kV4l2Monotonic,
    kMppPts,
    // Source compatibility for existing camera configurations.
    unknown = kUnknown,
    Unknown = kUnknown,
    v4l2_monotonic = kV4l2Monotonic,
    mpp_pts = kMppPts
};

/// Capture mode for one packed four-view stream. Width and total height are in pixels.
struct QuadCameraConfig
{
    std::string device;  // Required: use the device's /dev/v4l/by-id path when possible.
    std::uint32_t width = 1088;
    std::uint32_t height = 5120;
    std::uint32_t fps = 30;  // Requested UVC mode; measure delivered FPS separately.
    std::uint32_t queue_depth = 4;
    int mpp_device_id = 1;  // Use a different MPP ID from any simultaneous Nori camera.
    QuadCaptureBackend backend = QuadCaptureBackend::kPlatformDefault;
    // Set the physical positions in the device's top-to-bottom packing order.
    std::array<QuadPosition, 4> positions{QuadPosition::kFrontLeft, QuadPosition::kFrontRight,
        QuadPosition::kRearRight, QuadPosition::kRearLeft};
    DecoderInputPoolConfig decoder_input_pool;
};

/// Rectangle in decoded pixels, relative to the top-left of the full image.
struct QuadView
{
    std::uint32_t slot = 0;  // Calibration slot in the range 0..3, independent of camera_id.
    QuadPosition position = QuadPosition::kFrontLeft;
    std::uint32_t x = 0, y = 0, width = 0, height = 0;
};

/// Divide the packed image into four equally tall, chroma-aligned rectangles.
/// @param width Positive even image width in pixels.
/// @param height Positive full image height in pixels, divisible by eight.
/// @param positions Physical positions in top-to-bottom order, each used once.
/// @return Rectangles indexed by calibration slot.
/// @throws std::invalid_argument for invalid dimensions or repeated or invalid positions.
std::array<QuadView, 4> MakeQuadViews(
    std::uint32_t width, std::uint32_t height, const std::array<QuadPosition, 4>& positions);
/// Compatibility entry point for existing camera consumers. Use MakeQuadViews().
std::array<QuadView, 4> make_quad_views(
    std::uint32_t width, std::uint32_t height, const std::array<QuadPosition, 4>& positions);

/// Plane offset from the buffer base, row stride and total plane size, all in bytes.
struct QuadPlane
{
    std::size_t offset = 0, stride = 0, size = 0;
};

/// Read-only compressed or NV12 buffer borrowed from a QuadFrame. Size is in bytes.
/// The NV12 planes share one buffer, while MJPEG requires decoding before cropping.
struct QuadImage
{
    QuadPixelFormat format = QuadPixelFormat::kMjpeg;
    const std::uint8_t* data = nullptr;
    std::size_t size = 0;
    int dma_fd = -1;  // Borrowed. -1 for host V4L2 compressed JPEG.
    std::uint32_t width = 0, height = 0;
    std::array<QuadPlane, 2> planes{};  // NV12 only; MJPEG has no pixel row stride.
};

/// Capture timing and sequence information. Use source_sequence only when marked valid.
struct QuadFrameMetadata
{
    std::uint64_t frame_index = 0;  // Delivery index within this camera instance.
    std::uint64_t source_timestamp_us = 0;
    QuadClock clock = QuadClock::kUnknown;
    std::uint64_t host_received_ns = 0;  // steady_clock, not camera exposure time.
    std::uint32_t source_sequence = 0;
    std::uint32_t driver_flags = 0;
    bool source_sequence_valid = false;
    // Capture alone provides no validated exposure time. Associate UVC events separately.
    bool exposure_time_valid = false;
};

/// Per-camera delivery, discard and buffer-release counters.
struct QuadCaptureStats
{
    std::uint64_t delivered = 0;
    std::uint64_t stale_dropped = 0;
    std::uint64_t invalid_dropped = 0;
    std::uint64_t release_errors = 0;
};

namespace detail
{
struct QuadFrameState;
class QuadCapture;
}  // namespace detail

/// Move-only capture lease. The lease keeps the device and buffer alive. All returned references,
/// pointers and DMA-BUF descriptors expire with the lease. Never close the descriptor or write to
/// shared pixels. Synchronize DMA-BUF CPU access before reading the image.
class QuadFrame
{
public:
    /// Create an empty frame, as also returned when capture times out.
    QuadFrame() noexcept;
    ~QuadFrame();
    QuadFrame(QuadFrame&&) noexcept;
    QuadFrame& operator=(QuadFrame&&) noexcept;
    QuadFrame(const QuadFrame&) = delete;
    QuadFrame& operator=(const QuadFrame&) = delete;
    /// Return true if this frame owns a buffer.
    explicit operator bool() const noexcept;
    /// Borrow the packed image. An empty frame throws std::logic_error.
    const QuadImage& GetImage() const;
    /// Compatibility entry point for existing camera consumers. Use GetImage().
    const QuadImage& image() const;

    /// Borrow the four decoded pixel rectangles. An empty frame throws std::logic_error.
    const std::array<QuadView, 4>& GetViews() const;
    /// Compatibility entry point for existing camera consumers. Use GetViews().
    const std::array<QuadView, 4>& views() const;

    /// Borrow the capture metadata. An empty frame throws std::logic_error.
    const QuadFrameMetadata& GetMetadata() const;
    /// Compatibility entry point for existing camera consumers. Use GetMetadata().
    const QuadFrameMetadata& metadata() const;

private:
    friend class QuadCamera;
    explicit QuadFrame(std::unique_ptr<detail::QuadFrameState> state) noexcept;
    std::unique_ptr<detail::QuadFrameState> state_;
};

/// Capture packed four-camera frames through V4L2 or MPP. Release frames promptly to
/// return buffers to the capture queue.
class QuadCamera
{
public:
    /// Open and start the selected backend.
    /// @param config Device, layout, positive frame rate, 2..32 buffers and nonnegative MPP ID.
    /// @throws std::invalid_argument for invalid settings or an incompatible decoder pool.
    /// @throws std::runtime_error if the backend is unavailable or device setup fails.
    explicit QuadCamera(QuadCameraConfig config);
    ~QuadCamera();
    QuadCamera(QuadCamera&&) noexcept;
    QuadCamera& operator=(QuadCamera&&) noexcept;
    QuadCamera(const QuadCamera&) = delete;
    QuadCamera& operator=(const QuadCamera&) = delete;
    /// Acquire the newest valid frame from a bounded drain of the capture queue. Calls serialize.
    /// @param timeout_ms Nonnegative wait in milliseconds. Zero polls without waiting.
    /// @return An owning lease or an empty frame if no valid frame arrives before timeout.
    /// @throws std::invalid_argument for negative timeouts, std::logic_error after move,
    ///     or std::runtime_error on capture failure.
    QuadFrame GetFrame(int timeout_ms = 1000);
    /// Compatibility entry point for existing camera consumers. Use GetFrame().
    QuadFrame get_frame(int timeout_ms = 1000);
    /// Borrow the configuration with the selected backend while this camera is alive.
    /// A moved-from camera throws std::logic_error.
    const QuadCameraConfig& GetConfig() const;
    /// Compatibility entry point for existing camera consumers. Use GetConfig().
    const QuadCameraConfig& config() const;

    /// Copy the current counters. A moved-from camera throws std::logic_error.
    QuadCaptureStats GetStats() const;
    /// Compatibility entry point for existing camera consumers. Use GetStats().
    QuadCaptureStats stats() const;

private:
    std::shared_ptr<detail::QuadCapture> capture_;
};

}  // namespace camera_sdk

#endif  // SPACEMIT_CAMERA_QUAD_CAMERA_H_
