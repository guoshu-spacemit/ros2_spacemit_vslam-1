/**
 * @file embedded_metadata.h
 * @brief Embedded stereo exposure and IMU metadata contracts.
 * SPDX-License-Identifier: Apache-2.0
 */
// Preserve the namespace-qualified SDK guard across consumer include trees.
// NOLINTNEXTLINE(build/header_guard)
#ifndef SPACEMIT_CAMERA_EMBEDDED_METADATA_H_
// NOLINTNEXTLINE(build/header_guard)
#define SPACEMIT_CAMERA_EMBEDDED_METADATA_H_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace camera_sdk
{

/// Maximum IMU records following the metadata header in a single frame.
constexpr std::size_t kMaxImuSamples = 11;

/// Borrowed luminance samples for one decode call. Width and height are in pixels.
/// Both strides are in bytes. Use a pixel stride of 1 for the NV12 Y plane or 2 for YUYV.
struct LumaView
{
    const std::uint8_t* data = nullptr;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::size_t row_stride = 0;
    std::size_t pixel_stride = 1;
};

/// Device time in microseconds and sensor-axis measurements. Check valid before using the
/// converted acceleration in m/s² and angular velocity in rad/s.
struct ImuSample
{
    std::uint32_t timestamp_raw_us = 0;
    std::uint64_t timestamp_us = 0;
    std::array<std::int16_t, 3> accel_raw{};
    std::array<std::int16_t, 3> gyro_raw{};
    std::array<float, 3> accel_m_s2{};
    std::array<float, 3> gyro_rad_s{};
    bool valid = false;
};

/// One exposure and imu_count records. Raw timestamps wrap at 32 bits. Camera::GetFrame()
/// extends the clock across frames and removes repeated boundary samples.
struct EmbeddedMetadata
{
    std::uint8_t protocol = 0;
    std::uint32_t exposure_start_raw_us = 0;
    std::uint32_t exposure_end_raw_us = 0;
    std::uint64_t exposure_start_us = 0;
    std::uint64_t exposure_end_us = 0;
    std::array<ImuSample, kMaxImuSamples> imu{};
    std::size_t imu_count = 0;
    bool valid = false;
};

/// Decode a single metadata strip without retaining the image or extending the device clock.
/// @param image Non-null view covering at least 160 columns and 763 rows. Each row must
///     span at least width times pixel_stride bytes.
/// @param metadata Output cleared on entry. Only raw timestamps are populated.
/// @param error Optional diagnostic written on failure.
/// @return True for a decoded block. Individual samples can be invalid. On failure, ignore
///     all output fields, including any partially decoded header.
bool DecodeEmbeddedMetadata(
    const LumaView& image, EmbeddedMetadata& metadata, std::string* error = nullptr);
/// Compatibility entry point for existing camera consumers. Use DecodeEmbeddedMetadata().
bool decode_embedded_metadata(
    const LumaView& image, EmbeddedMetadata& metadata, std::string* error = nullptr);

}  // namespace camera_sdk

#endif  // SPACEMIT_CAMERA_EMBEDDED_METADATA_H_
