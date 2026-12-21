/**
 * @file camera.h
 * @brief Native camera capture and frame-lease interfaces.
 * SPDX-License-Identifier: Apache-2.0
 */
// Preserve the namespace-qualified SDK guard across consumer include trees.
// NOLINTNEXTLINE(build/header_guard)
#ifndef SPACEMIT_CAMERA_CAMERA_H_
// NOLINTNEXTLINE(build/header_guard)
#define SPACEMIT_CAMERA_CAMERA_H_

#include "spacemit_camera/decoder_input_pool_config.h"
#include "spacemit_camera/embedded_metadata.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace camera_sdk
{

/// Pixel layout delivered by Frame::GetImage() after any required decoding.
enum class PixelFormat
{
    kYuyv422,
    kNv12,
    // Source compatibility for existing camera configurations.
    yuyv422 = kYuyv422,
    nv12 = kNv12
};

/// UVC transport format. MJPEG is decoded to NV12 before delivery.
enum class CaptureFormat
{
    kYuyv422,
    kMjpeg,
    // Source compatibility for existing camera configurations.
    yuyv422 = kYuyv422,
    mjpeg = kMjpeg
};

/// Requested capture mode. Dimensions and metadata_width are in pixels, fps in frames/s.
/// queue_depth controls capture buffers separately from the compressed input pool.
struct CameraConfig
{
    std::string device = "/dev/video9";
    std::uint32_t width = 4000;
    std::uint32_t height = 1200;
    std::uint32_t fps = 30;
    std::uint32_t metadata_width = 160;
    std::uint32_t queue_depth = 12;
    int mpp_device_id = 0;
    CaptureFormat capture_format = CaptureFormat::kYuyv422;
    DecoderInputPoolConfig decoder_input_pool;
};

/// Read-only image descriptor borrowed from a Frame. Size and row stride are in bytes.
/// The data pointer and DMA-BUF descriptor share the frame lease. Never close dma_fd.
struct ImageView
{
    int dma_fd = -1;
    const std::uint8_t* data = nullptr;
    std::size_t size = 0;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::size_t stride = 0;
    PixelFormat format = PixelFormat::kYuyv422;

    // The metadata region begins at metadata_x. The packed stereo ROI starts
    // at stereo_x and spans stereo_width pixels within the same DMA-BUF.
    std::uint32_t metadata_x = 0;
    std::uint32_t stereo_x = 160;
    std::uint32_t stereo_width = 3840;
};

namespace detail
{
struct FrameState;
struct CameraState;
}  // namespace detail

// Owns a capture buffer lease. The SDK releases the buffer with the lease.
// Keep the lease alive while using its borrowed references, pixels or DMA-BUF
// descriptor. Use DMA-BUF CPU synchronization before reading shared pixels.
class Frame
{
public:
    /// Create an empty lease. Moving a frame transfers its buffer to the destination.
    Frame() noexcept;
    ~Frame();
    Frame(Frame&&) noexcept;
    Frame& operator=(Frame&&) noexcept;
    Frame(const Frame&) = delete;
    Frame& operator=(const Frame&) = delete;

    /// Return true while this frame owns a capture buffer, even if metadata is invalid.
    explicit operator bool() const noexcept;
    /// Borrow the full image, including metadata columns. An empty frame throws std::logic_error.
    const ImageView& GetImage() const;
    /// Compatibility entry point for existing camera consumers. Use GetImage().
    const ImageView& image() const;

    /// Borrow the decoded metadata. Check valid before using the extended microsecond timestamps
    /// and check each IMU sample separately. An empty frame throws std::logic_error.
    const EmbeddedMetadata& GetMetadata() const;
    /// Compatibility entry point for existing camera consumers. Use GetMetadata().
    const EmbeddedMetadata& metadata() const;

private:
    friend class Camera;
    explicit Frame(std::unique_ptr<detail::FrameState> state) noexcept;
    std::unique_ptr<detail::FrameState> state_;
};

/// Capture stereo images and embedded IMU samples. Release frames promptly so the device
/// can reuse buffers. A frame retains the capture state even if the camera is destroyed.
class Camera
{
public:
    /// Open the configured MPP device and start capture.
    /// @param config Width must exceed metadata_width. Height must be at least 763 pixels.
    /// @throws std::invalid_argument for invalid geometry or an incompatible decoder pool.
    /// @throws std::runtime_error if MPP is unavailable or device setup fails.
    explicit Camera(CameraConfig config = {});
    ~Camera();
    Camera(Camera&&) noexcept;
    Camera& operator=(Camera&&) noexcept;
    Camera(const Camera&) = delete;
    Camera& operator=(const Camera&) = delete;

    /// Acquire one frame. Calls on the same camera serialize.
    /// @param timeout_ms Wait time in milliseconds passed to the MPP capture or decode backend.
    /// @return An owning frame lease. A metadata error leaves the pixels accessible.
    /// @throws std::logic_error on a moved-from camera.
    /// @throws std::runtime_error on backend errors, including a reported capture timeout.
    Frame GetFrame(int timeout_ms = 1000);
    /// Compatibility entry point for existing camera consumers. Use GetFrame().
    Frame get_frame(int timeout_ms = 1000);

    /// Borrow the configuration while the camera is alive. A moved-from camera throws
    /// std::logic_error.
    const CameraConfig& GetConfig() const;
    /// Compatibility entry point for existing camera consumers. Use GetConfig().
    const CameraConfig& config() const;

private:
    std::shared_ptr<detail::CameraState> state_;
};

}  // namespace camera_sdk

#endif  // SPACEMIT_CAMERA_CAMERA_H_
