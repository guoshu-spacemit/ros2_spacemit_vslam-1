/**
 * @file camera_clock.h
 * @brief Camera exposure-clock extension and epoch timestamp alignment.
 * SPDX-License-Identifier: Apache-2.0
 */
// Preserve the namespace-qualified SDK guard across consumer include trees.
// NOLINTNEXTLINE(build/header_guard)
#ifndef SPACEMIT_CAMERA_CAMERA_CLOCK_H_
// NOLINTNEXTLINE(build/header_guard)
#define SPACEMIT_CAMERA_CAMERA_CLOCK_H_

#include <cstdint>
#include <string>

namespace camera_sdk
{

// Maps the camera's wrapping 32-bit microsecond clock into ROS time. A clock
// update is intentionally a two-step operation: Preview() validates a decoded
// metadata block without changing state, then Commit() advances the anchor.
// This prevents recycled decoder frames from moving the hardware clock back.
class CameraClock
{
public:
    /// Image timestamp convention used when validating recorded exposure metadata.
    enum class ExposureReference
    {
        kStart,
        kMidpoint,
        // Source compatibility for existing camera configurations.
        Start = kStart,
        Midpoint = kMidpoint
    };

    /// Candidate device clock extension in microseconds and ROS exposure bounds in nanoseconds.
    struct FrameTimestamps
    {
        std::uint32_t exposure_end_raw_us{0};
        std::int64_t exposure_end_extended_us{0};
        std::int64_t epoch_offset_ns{0};
        std::int64_t exposure_start_ns{0};
        std::int64_t exposure_end_ns{0};

        /// Return the midpoint on the ROS clock, rounded down to whole nanoseconds.
        std::int64_t GetExposureMidpointNs() const
        {
            return exposure_start_ns + (exposure_end_ns - exposure_start_ns) / 2;
        }

        /// Compatibility entry point for existing camera consumers. Use GetExposureMidpointNs().
        std::int64_t exposure_midpoint_ns() const { return GetExposureMidpointNs(); }
    };

    /// Discard the committed offset and counter anchor before starting another stream.
    void Reset();
    /// Compatibility entry point for existing camera consumers. Use Reset().
    void reset();

    /// Validate one exposure without changing the anchor. Serialize preview and commit per stream.
    /// @param exposure_start_raw_us Wrapping device counter at exposure start, in microseconds.
    /// @param exposure_end_raw_us End counter, 1..1000000 microseconds after the start.
    /// @param ros_now_ns Positive ROS time in nanoseconds. The first end stamp anchors the clock.
    /// @param timestamps Required output, written only on success.
    /// @param error Optional diagnostic written on failure.
    /// @return False for invalid input, a regressed end stamp or invalid mapped times.
    bool Preview(std::uint32_t exposure_start_raw_us, std::uint32_t exposure_end_raw_us,
        std::int64_t ros_now_ns, FrameTimestamps* timestamps, std::string* error = nullptr) const;
    /// Compatibility entry point for existing camera consumers. Use Preview().
    bool preview(std::uint32_t exposure_start_raw_us, std::uint32_t exposure_end_raw_us,
        std::int64_t ros_now_ns, FrameTimestamps* timestamps, std::string* error = nullptr) const;

    /// Preview the same raw microsecond counters using a recorded image timestamp.
    /// @param recorded_image_ns Positive recorded image time on the ROS clock, in nanoseconds.
    /// @param reference Select the start or midpoint convention used by the recording.
    /// @param timestamps Required output, written only on success.
    /// @param error Optional diagnostic written on failure.
    /// @return False if validation fails or the mapped time disagrees with the recording.
    bool PreviewRecorded(std::uint32_t exposure_start_raw_us, std::uint32_t exposure_end_raw_us,
        std::int64_t recorded_image_ns, ExposureReference reference, FrameTimestamps* timestamps,
        std::string* error = nullptr) const;
    /// Compatibility entry point for existing camera consumers. Use PreviewRecorded().
    bool preview_recorded(std::uint32_t exposure_start_raw_us, std::uint32_t exposure_end_raw_us,
        std::int64_t recorded_image_ns, ExposureReference reference, FrameTimestamps* timestamps,
        std::string* error = nullptr) const;

    /// Adopt the successful preview for an accepted frame. Never commit a rejected or stale frame.
    void Commit(const FrameTimestamps& timestamps);
    /// Compatibility entry point for existing camera consumers. Use Commit().
    void commit(const FrameTimestamps& timestamps);

    /// Map a raw microsecond count within half a counter cycle of the last committed end stamp.
    /// Return ROS nanoseconds, or zero before the first commit.
    std::int64_t GetRosTimeNs(std::uint32_t raw_us) const;
    /// Compatibility entry point for existing camera consumers. Use GetRosTimeNs().
    std::int64_t ros_time_ns(std::uint32_t raw_us) const;

    /// Return true after a successful preview has been committed since the last reset.
    bool IsInitialized() const;
    /// Compatibility entry point for existing camera consumers. Use IsInitialized().
    bool initialized() const;

private:
    static std::int32_t SignedDelta(std::uint32_t value, std::uint32_t reference);

    bool initialized_{false};
    std::uint32_t anchor_raw_us_{0};
    std::int64_t anchor_extended_us_{0};
    std::int64_t epoch_offset_ns_{0};
};

}  // namespace camera_sdk

#endif  // SPACEMIT_CAMERA_CAMERA_CLOCK_H_
