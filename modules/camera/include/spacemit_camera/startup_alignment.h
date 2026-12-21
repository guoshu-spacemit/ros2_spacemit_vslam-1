/**
 * @file startup_alignment.h
 * @brief Frame-driven exposure alignment and restoration controls.
 * SPDX-License-Identifier: Apache-2.0
 */
// Preserve the namespace-qualified SDK guard across consumer include trees.
// NOLINTNEXTLINE(build/header_guard)
#ifndef SPACEMIT_CAMERA_STARTUP_ALIGNMENT_H_
// NOLINTNEXTLINE(build/header_guard)
#define SPACEMIT_CAMERA_STARTUP_ALIGNMENT_H_

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace camera_sdk
{

// Controls are deliberately separate from the frame-driven state machine.
// Implementations must save the current mode/value before changing either.
class ExposureControl
{
public:
    virtual ~ExposureControl() = default;
    /// Override this hook to apply a manual exposure of value microseconds.
    virtual void set_exposure_us(int value) = 0;

    /// Apply value microseconds via the control implementation. V4L2 rounds to 100 µs units
    /// and throws std::runtime_error if the device rejects the value or step.
    void SetExposureUs(int value) { set_exposure_us(value); }

    /// Override this hook to restore the saved value and mode. Repeated calls must be safe.
    virtual void restore() = 0;

    /// Restore the original exposure settings. V4L2 reports failures via std::runtime_error.
    void Restore() { restore(); }
};

/// Open the V4L2 device path and save its current exposure value and mode.
/// @return Exclusive ownership of the control handle. Call Restore() after changing exposure.
/// @throws std::runtime_error if the device or required controls are unavailable.
std::unique_ptr<ExposureControl> OpenV4l2Exposure(const std::string& device);
/// Compatibility entry point for existing camera consumers. Use OpenV4l2Exposure().
std::unique_ptr<ExposureControl> open_v4l2_exposure(const std::string& device);

/// Vary exposure until a unique GPIO match is found, then restore settings and verify continuity.
class StartupAlignment
{
public:
    /// The caller uses enabled to decide whether to construct this controller. Construction
    /// starts alignment immediately. All exposure durations and tolerances are in microseconds.
    struct Config
    {
        bool enabled{false};
        int timeout_ms{10000};
        unsigned frames_per_step{4};
        int tolerance_us{100};
        std::vector<int> exposure_us{
            2000, 7000, 3500, 11000, 5000, 15000, 2500, 9000, 4000, 13000, 6000, 18000};
    };

    /// Called during acquisition, timeout and cleanup. Do not throw or reenter this controller.
    using Log = std::function<void(const std::string&)>;
    /// Validate settings, apply the first exposure and start the timeout watchdog.
    /// @param config Sequence and timing bounds accepted by Validate().
    /// @param control Non-null owned exposure controller. Restoration is attempted on failure.
    /// @param log Required callback. It can run on the watchdog or caller thread.
    /// @throws std::invalid_argument for invalid settings. Setup failures propagate to the caller.
    StartupAlignment(Config config, std::unique_ptr<ExposureControl> control, Log log);
    /// Stop the watchdog, join its thread and attempt to restore the original exposure.
    ~StartupAlignment();
    /// Call once per decoded metadata frame, in capture order.
    /// @param exposure_us Measured exposure duration in microseconds.
    /// @param matched True when this exposure has a verified GPIO match.
    /// @return True once restoration and continuity checks have completed. Readiness remains
    ///     latched, so check the current frame's match separately. Failure withholds readiness.
    bool Observe(std::uint32_t exposure_us, bool matched);
    /// Compatibility entry point for existing camera consumers. Use Observe().
    bool observe(std::uint32_t exposure_us, bool matched);

    /// Check the requested sequence without accessing the camera.
    /// @throws std::invalid_argument unless timeout_ms is 100..120000, frames_per_step is
    ///     1..64, tolerance_us is 0..1000 and 3..64 exposures each lie in 100..1000000 µs.
    static void Validate(const Config& config);
    /// Compatibility entry point for existing camera consumers. Use Validate().
    static void validate(const Config& config);

private:
    enum class State
    {
        kAcquiring,
        kRestoring,
        kReady,
        kFailed,
        // Source compatibility for existing camera configurations.
        Acquiring = kAcquiring,
        Restoring = kRestoring,
        Ready = kReady,
        Failed = kFailed
    };
    void Fail(const std::string& reason);
    Config config_;
    std::unique_ptr<ExposureControl> control_;
    Log log_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::thread watchdog_;
    bool stopping_{false};
    State state_{State::kAcquiring};
    std::size_t step_{0};
    unsigned observed_{0};
    std::int64_t stable_duration_{-1};
    std::int64_t previous_duration_{-1};
};
}  // namespace camera_sdk

#endif  // SPACEMIT_CAMERA_STARTUP_ALIGNMENT_H_
