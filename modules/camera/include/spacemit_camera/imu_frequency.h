/**
 * @file imu_frequency.h
 * @brief Resolve IMU sampling frequency from immutable camera configuration.
 * SPDX-License-Identifier: Apache-2.0
 */
// Preserve the namespace-qualified SDK guard across consumer include trees.
// NOLINTNEXTLINE(build/header_guard)
#ifndef SPACEMIT_CAMERA_IMU_FREQUENCY_H_
// NOLINTNEXTLINE(build/header_guard)
#define SPACEMIT_CAMERA_IMU_FREQUENCY_H_

#include <optional>
#include <string>

namespace camera_sdk
{

/// Resolve the IMU sampling rate in hertz, independent of frame delivery latency.
/// @param nominal_frequency_hz Explicit rate. When supplied the other inputs are ignored.
/// @param samples_per_frame Positive number of IMU samples per captured frame.
/// @param camera_fps Positive capture rate in frames per second.
/// @return The explicit rate or samples_per_frame multiplied by camera_fps.
/// @throws std::runtime_error for invalid input or a rate outside (0, 5000] Hz.
double ResolveImuFrequencyHz(
    std::optional<double> nominal_frequency_hz, int samples_per_frame, int camera_fps);

/// Read the camera JSON at path. Requires imu.enabled to be true.
/// A positive camera_fps_override replaces camera.fps only when deriving the rate.
/// @return IMU samples per second, preferring imu.nominal_frequency_hz when present.
/// @throws std::runtime_error if reading, parsing or validating the configuration fails.
double LoadImuFrequencyHz(const std::string& path, int camera_fps_override = 0);

}  // namespace camera_sdk

#endif  // SPACEMIT_CAMERA_IMU_FREQUENCY_H_
