/**
 * @file gpio_exposure.h
 * @brief Interrupt-driven GPIO exposure timestamps and matching.
 * SPDX-License-Identifier: Apache-2.0
 */
// Preserve the namespace-qualified SDK guard across consumer include trees.
// NOLINTNEXTLINE(build/header_guard)
#ifndef SPACEMIT_CAMERA_GPIO_EXPOSURE_H_
// NOLINTNEXTLINE(build/header_guard)
#define SPACEMIT_CAMERA_GPIO_EXPOSURE_H_
#include "spacemit_camera/exposure_matcher.h"
#include <exception>
#include <mutex>
#include <thread>

namespace camera_sdk
{
// GPIO cdev v2 reader: kernel timestamps, interrupt-driven blocking wait.
// Never unexports GPIOs, modifies pinmux, or controls camera exposure.
class GpioExposure
{
public:
    /// Request both edges and start the reader thread. Destruction stops and joins the reader.
    /// @param chip GPIO character-device path, for example /dev/gpiochip0.
    /// @param line Zero-based line offset within this chip.
    /// @param active_low Invert the input so a logical rising edge marks exposure start.
    /// @param config Matching thresholds and maximum retained pulse count.
    /// @throws std::invalid_argument for invalid thresholds. Device setup errors throw
    ///     std::runtime_error.
    GpioExposure(
        const std::string& chip, unsigned line, bool active_low, ExposureMatcher::Config config);
    ~GpioExposure();
    GpioExposure(const GpioExposure&) = delete;
    GpioExposure& operator=(const GpioExposure&) = delete;
    /// Submit one device exposure in nanoseconds, in capture order. Return its matched
    /// CLOCK_MONOTONIC interval, or nullopt if unverified or the reader has failed.
    /// The reader runs independently. This call uses only the pulses already received.
    std::optional<ExposureMatcher::Exposure> Match(ExposureMatcher::Exposure device);
    /// Compatibility entry point for existing camera consumers. Use Match().
    std::optional<ExposureMatcher::Exposure> match(ExposureMatcher::Exposure device);

    /// Copy the matcher status or reader error, including the discontinuity count.
    std::string GetStatus() const;
    /// Compatibility entry point for existing camera consumers. Use GetStatus().
    std::string status() const;

    /// Return a permanent reader failure description, or nullopt while no failure is recorded.
    std::optional<std::string> GetFailure() const;
    /// Compatibility entry point for existing camera consumers. Use GetFailure().
    std::optional<std::string> failure() const;

    /// Discard buffered pulses and restart matching. A failed reader stays stopped.
    void Reset();
    /// Compatibility entry point for existing camera consumers. Use Reset().
    void reset();

    /// Return CLOCK_MONOTONIC in nanoseconds, using the same clock as the GPIO edges.
    static std::int64_t GetMonotonicNs();
    /// Compatibility entry point for existing camera consumers. Use GetMonotonicNs().
    static std::int64_t monotonic_ns();

private:
    void Run() noexcept;
    void Invalidate(const std::string& reason);
    ExposureMatcher::Config config_;
    ExposureMatcher matcher_;
    mutable std::mutex mutex_;
    std::deque<ExposureMatcher::Exposure> pairs_;
    std::thread worker_;
    int line_fd_{-1}, stop_fd_{-1};
    std::exception_ptr reader_failure_;
    std::uint64_t discontinuities_{0};
};
}  // namespace camera_sdk

#endif  // SPACEMIT_CAMERA_GPIO_EXPOSURE_H_
