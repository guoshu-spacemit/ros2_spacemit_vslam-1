/**
 * @file seeker_stream.h
 * @brief Transport-independent Seeker event and image association.
 * SPDX-License-Identifier: Apache-2.0
 */
// Preserve the namespace-qualified SDK guard across consumer include trees.
// NOLINTNEXTLINE(build/header_guard)
#ifndef SPACEMIT_CAMERA_SEEKER_STREAM_H_
// NOLINTNEXTLINE(build/header_guard)
#define SPACEMIT_CAMERA_SEEKER_STREAM_H_

#include "spacemit_camera/quad_camera.h"
#include "spacemit_camera/seeker_protocol.h"

#include <mutex>

namespace camera_sdk
{

/// Set the event policy, device-to-host offset filter and top-to-bottom image order.
/// clock_alpha weights the newest offset sample. A jump above clock_reset_threshold_ns
/// replaces the previous estimate before filtering.
struct SeekerStreamConfig
{
    SeekerEnvelopePolicy envelope_policy = SeekerEnvelopePolicy::kRequireV1;
    bool map_host_time = true;
    double clock_alpha = 0.00001;
    std::uint64_t clock_reset_threshold_ns = 50000000;
    std::array<QuadPosition, 4> positions{QuadPosition::kFrontLeft, QuadPosition::kFrontRight,
        QuadPosition::kRearRight, QuadPosition::kRearLeft};
};

/// Owned event and callback timestamps. The callback header stays zero for UVC and
/// calibration events. Use event.header to inspect their original device timestamps.
struct SeekerEventFrame
{
    SeekerEvent event;  // All original fields, including device timestamp, sequence and flags.
    SeekerEventHeader output_header;  // Official callback convention; IMU sequence is 1.
    bool time_mapped = false;
};

/// Image descriptor with copied metadata and borrowed pixels. Check timestamp_valid before
/// using the latest UVC timestamp, then time_mapped to identify the host clock mapping.
struct SeekerImageFrame
{
    QuadImage image;  // Borrowed from the caller, which must retain its owning QuadFrame/buffer.
    std::array<QuadView, 4> views{};
    SeekerEventHeader device_header;  // Latest received UVC information, including its sequence.
    SeekerEventHeader output_header;  // Image sequence starts at 1, as in the official SDK.
    bool timestamp_valid = false;     // At least one UVC event has been received.
    bool time_mapped = false;
};

// Transport-independent Seeker four-camera processing, shared by live adapters
// and recorded-data replay. No device I/O, clock reads, worker threads or queues.
// Serialize event submissions in receive order. Event and image calls may run
// concurrently; an image snapshots the latest UVC event and clock mapping.
class SeekerStream
{
public:
    /// Start without a clock mapping or a UVC timestamp.
    /// @throws std::invalid_argument for clock_alpha outside (0, 1], a zero reset threshold,
    ///     or a layout that omits or repeats a camera position.
    explicit SeekerStream(SeekerStreamConfig config = {});

    /// Decode an event, updating the UVC anchor or the IMU clock offset as appropriate.
    /// @param data Complete event buffer borrowed for this call.
    /// @param size Buffer length in bytes, as accepted by DecodeSeekerEvent().
    /// @param output Owned event and callback header. Sensor flags and units are preserved.
    /// @param host_reference Optional host seconds and nanoseconds sampled for this IMU event.
    ///     The sequence is ignored. Null retains the existing mapping, if any.
    /// @param error Optional diagnostic, cleared on success.
    /// @return False on decode or timestamp errors, leaving output and stream state unchanged.
    bool ProcessEvent(const std::uint8_t* data, std::size_t size, SeekerEventFrame& output,
        const SeekerEventHeader* host_reference = nullptr, std::string* error = nullptr);
    /// Compatibility entry point for existing camera consumers. Use ProcessEvent().
    bool process_event(const std::uint8_t* data, std::size_t size, SeekerEventFrame& output,
        const SeekerEventHeader* host_reference = nullptr, std::string* error = nullptr);

    /// Associate one image with the most recent UVC event and advance the image sequence.
    /// @param image Packed MJPEG bytes or NV12 buffer with a mapped address or DMA-BUF descriptor.
    /// @param output Copies the descriptor and timing fields. Keep the owning frame alive while
    ///     accessing pixels or descriptors. Until the first UVC event, timestamp_valid is false.
    /// @param error Optional diagnostic, cleared on success.
    /// @return False for invalid buffers, geometry or clock overflow. Output and sequence then
    ///     remain unchanged.
    bool ProcessImage(
        const QuadImage& image, SeekerImageFrame& output, std::string* error = nullptr);
    /// Compatibility entry point for existing camera consumers. Use ProcessImage().
    bool process_image(
        const QuadImage& image, SeekerImageFrame& output, std::string* error = nullptr);

    /// Begin a new session by clearing the offset, the last UVC event and the image sequence.
    void Reset();
    /// Compatibility entry point for existing camera consumers. Use Reset().
    void reset();

private:
    SeekerStreamConfig config_;
    std::mutex mutex_;
    double offset_ns_ = 0;
    bool clock_ready_ = false;
    bool uvc_ready_ = false;
    SeekerEventHeader uvc_header_;
    std::uint32_t image_sequence_ = 0;
};

}  // namespace camera_sdk

#endif  // SPACEMIT_CAMERA_SEEKER_STREAM_H_
