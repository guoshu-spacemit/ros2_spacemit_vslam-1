// Associate Seeker events with bounded image sequences.

#include "spacemit_camera/seeker_stream.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace camera_sdk
{
namespace
{
bool Fail(std::string* error, const char* message)
{
    if (error)
        *error = message;
    return false;
}

bool Adjust(const SeekerEventHeader& source, double offset, SeekerEventHeader& output)
{
    std::uint64_t timestamp;
    if (!SeekerTimestampNs(source, timestamp) || !std::isfinite(offset) ||
        offset >= std::ldexp(1.0, 64) || offset <= -std::ldexp(1.0, 64))
        return false;
    // Match the vendor's truncation of the floating offset; keep the integer
    // source timestamp out of floating point to retain its nanosecond precision.
    if (offset >= 0)
    {
        const auto delta = static_cast<std::uint64_t>(offset);
        if (timestamp > std::numeric_limits<std::uint64_t>::max() - delta)
            return false;
        timestamp += delta;
    }
    else
    {
        const auto delta = static_cast<std::uint64_t>(-offset);
        if (timestamp < delta)
            return false;
        timestamp -= delta;
    }
    output = source;
    output.seconds = timestamp / 1000000000;
    output.nanoseconds = timestamp % 1000000000;
    return true;
}
}  // namespace

SeekerStream::SeekerStream(SeekerStreamConfig config) : config_(std::move(config))
{
    if (!std::isfinite(config_.clock_alpha) || config_.clock_alpha <= 0 ||
        config_.clock_alpha > 1 || config_.clock_reset_threshold_ns == 0)
        throw std::invalid_argument("invalid Seeker clock filter configuration");
    MakeQuadViews(2, 8, config_.positions);
}

bool SeekerStream::ProcessEvent(const std::uint8_t* data, std::size_t size,
    SeekerEventFrame& output, const SeekerEventHeader* host_reference, std::string* error)
{
    SeekerEventFrame next;
    if (!DecodeSeekerEvent(data, size, next.event, error, config_.envelope_policy))
        return false;
    std::uint64_t device_ns;
    if (!SeekerTimestampNs(next.event.header, device_ns))
        return Fail(error, "invalid Seeker device timestamp");
    std::lock_guard<std::mutex> lock(mutex_);
    auto offset = offset_ns_;
    auto clock_ready = clock_ready_;
    if (next.event.type == SeekerEventType::kSensorCustom)
    {
        if (config_.map_host_time && host_reference)
        {
            std::uint64_t host_ns;
            if (!SeekerTimestampNs(*host_reference, host_ns))
                return Fail(error, "invalid Seeker host reference");
            const double measured = host_ns >= device_ns
                ? static_cast<double>(host_ns - device_ns)
                : -static_cast<double>(device_ns - host_ns);
            if (!clock_ready ||
                std::abs(measured - offset) > static_cast<double>(config_.clock_reset_threshold_ns))
                offset = measured;
            // Disable floating-point contraction for this source in CMake:
            // RISC-V FMA must not change official x86 rounding in replay.
            offset = config_.clock_alpha * measured + (1.0 - config_.clock_alpha) * offset;
            clock_ready = true;
        }
        if (!Adjust(next.event.header, offset, next.output_header))
            return Fail(error, "Seeker mapped timestamp overflow");
        next.output_header.sequence = 1;
        next.time_mapped = clock_ready;
    }
    // The official event callback header is zero for UVC/calibration events;
    // their device headers remain available in next.event.header.
    if (next.event.type == SeekerEventType::kUvcInfo)
    {
        uvc_header_ = next.event.header;
        uvc_ready_ = true;
    }
    offset_ns_ = offset;
    clock_ready_ = clock_ready;
    output = std::move(next);
    if (error)
        error->clear();
    return true;
}

bool SeekerStream::process_event(const std::uint8_t* data, std::size_t size,
    SeekerEventFrame& output, const SeekerEventHeader* host_reference, std::string* error)
{
    return ProcessEvent(data, size, output, host_reference, error);
}

bool SeekerStream::ProcessImage(
    const QuadImage& image, SeekerImageFrame& output, std::string* error)
{
    SeekerImageFrame next;
    if (image.format != QuadPixelFormat::kMjpeg && image.format != QuadPixelFormat::kNv12)
        return Fail(error, "unsupported Seeker image format");
    if ((image.format == QuadPixelFormat::kMjpeg && (!image.data || image.size == 0)) ||
        (image.format == QuadPixelFormat::kNv12 && image.dma_fd < 0 && !image.data))
        return Fail(error, "missing Seeker image buffer");
    try
    {
        next.views = MakeQuadViews(image.width, image.height, config_.positions);
    }
    catch (const std::invalid_argument&)
    {
        return Fail(error, "invalid Seeker quad image layout");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    next.image = image;
    next.device_header = uvc_header_;
    if (!Adjust(uvc_header_, offset_ns_, next.output_header))
        return Fail(error, "Seeker image timestamp overflow");
    next.output_header.sequence = image_sequence_ + 1U;
    next.timestamp_valid = uvc_ready_;
    next.time_mapped = clock_ready_;
    image_sequence_ = next.output_header.sequence;
    output = std::move(next);
    if (error)
        error->clear();
    return true;
}

bool SeekerStream::process_image(
    const QuadImage& image, SeekerImageFrame& output, std::string* error)
{
    return ProcessImage(image, output, error);
}

void SeekerStream::Reset()
{
    std::lock_guard<std::mutex> lock(mutex_);
    offset_ns_ = 0;
    clock_ready_ = false;
    uvc_ready_ = false;
    uvc_header_ = {};
    image_sequence_ = 0;
}

void SeekerStream::reset()
{
    Reset();
}

}  // namespace camera_sdk
