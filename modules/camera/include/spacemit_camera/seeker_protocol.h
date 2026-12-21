/**
 * @file seeker_protocol.h
 * @brief Seeker event wire contracts and validated message decoding.
 * SPDX-License-Identifier: Apache-2.0
 */
// Preserve the namespace-qualified SDK guard across consumer include trees.
// NOLINTNEXTLINE(build/header_guard)
#ifndef SPACEMIT_CAMERA_SEEKER_PROTOCOL_H_
// NOLINTNEXTLINE(build/header_guard)
#define SPACEMIT_CAMERA_SEEKER_PROTOCOL_H_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace camera_sdk
{

// Public Seeker protocol v1. These are wire values, not host-time estimates.
enum class SeekerEventType : std::uint32_t
{
    kSensorCustom = 0x49430104,
    kUvcInfo = 0x49430110,
    kCameraCalibration = 0x44430107,
    // Source compatibility for existing camera configurations.
    sensor_custom = kSensorCustom,
    uvc_info = kUvcInfo,
    camera_calibration = kCameraCalibration
};

/// Source clock seconds, fractional nanoseconds and sequence number, as received.
struct SeekerEventHeader
{
    std::uint64_t seconds = 0;
    std::uint64_t nanoseconds = 0;
    std::uint32_t sequence = 0;
};

/// Per-slot camera calibration in the device model and sensor coordinates.
struct SeekerCameraCalibration
{
    std::uint8_t camera_id = 0;
    // Preserve the vendor model ID, including unknown models.
    std::uint32_t model = 0;
    // Vendor T_cam_imu and T_cn_cnm1: qw, qx, qy, qz, tx, ty, tz.
    std::array<double, 7> camera_from_imu{};
    std::array<double, 7> camera_from_previous{};
    // Preserve k1, k2, p1, p2, k3 without reinterpreting model semantics.
    std::array<double, 5> distortion{};
    double xi = 0;
    double fx = 0;
    double fy = 0;
    double cx = 0;
    double cy = 0;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
};

/// Raw calibration response. Check the device configuration before selecting slots.
struct SeekerCalibration
{
    // Marked reserved in the public SDK; this is not a camera-count bitmask.
    std::uint64_t calibration_flag = 0;
    std::uint32_t fx = 0;
    std::uint32_t fy = 0;
    // Protocol slots are not automatically eight physical cameras.
    std::array<SeekerCameraCalibration, 8> cameras{};
};

/// Sensor values and covariance arrays in device units. Consult valid_flags before use.
struct SeekerSensorSample
{
    std::uint64_t valid_flags = 0;
    std::array<double, 4> orientation_wxyz{};
    std::array<double, 9> orientation_covariance{};
    std::array<double, 3> angular_velocity{};
    std::array<double, 9> angular_velocity_covariance{};
    std::array<double, 3> linear_acceleration{};
    std::array<double, 9> linear_acceleration_covariance{};
    std::array<double, 3> magnetic_field{};
    std::array<double, 9> magnetic_field_covariance{};
    double pressure = 0;
    double temperature = 0;
};

/// Owned decoded event. The type selects the sensor or calibration payload, if present.
struct SeekerEvent
{
    std::uint8_t protocol_version = 0;
    std::uint8_t protocol_type = 0;
    SeekerEventType type = SeekerEventType::kUvcInfo;
    SeekerEventHeader header;
    SeekerCalibration calibration;
    SeekerSensorSample sensor;
};

/// Size in bytes of the complete wire envelope and fixed-size payload union.
constexpr std::size_t kSeekerEventWireSize = 1696;
// Retained for consumers of the original wire protocol.
constexpr std::size_t seeker_event_wire_size = kSeekerEventWireSize;

/// Choose whether to accept devices that omit version and protocol type.
enum class SeekerEnvelopePolicy
{
    kRequireV1,
    // Observed on Omni Depth USB event transfers. Only accepts (0, 0) for
    // kSensorCustom and kUvcInfo. The output retains the zero version.
    kAllowLegacyZero,
    // Source compatibility for existing camera configurations.
    require_v1 = kRequireV1,
    allow_legacy_zero = kAllowLegacyZero
};

/// Decode one complete little-endian message without converting sensor units or clocks.
/// @param data Non-null buffer borrowed only during this call.
/// @param size Message bytes. Use 40 for UVC, 456 for a sensor sample, or
///     kSeekerEventWireSize for any complete event union, including calibration.
/// @param output Owned decoded fields, unchanged on failure.
/// @param error Optional diagnostic, cleared on success.
/// @param policy Permitted wire envelopes.
/// @return True for a supported envelope, event type and length. The caller must assess
///     physical calibration and timestamp validity separately.
bool DecodeSeekerEvent(const std::uint8_t* data, std::size_t size, SeekerEvent& output,
    std::string* error = nullptr, SeekerEnvelopePolicy policy = SeekerEnvelopePolicy::kRequireV1);
/// Compatibility entry point for existing camera consumers. Use DecodeSeekerEvent().
bool decode_seeker_event(const std::uint8_t* data, std::size_t size, SeekerEvent& output,
    std::string* error = nullptr, SeekerEnvelopePolicy policy = SeekerEnvelopePolicy::require_v1);

/// Return an owned version 1 calibration query ready to send through the device transport.
std::array<std::uint8_t, kSeekerEventWireSize> MakeSeekerCameraCalibrationRequest();
/// Compatibility entry point for existing camera consumers. Use
/// MakeSeekerCameraCalibrationRequest().
std::array<std::uint8_t, kSeekerEventWireSize> make_seeker_camera_calibration_request();

/// Combine the seconds and fractional nanoseconds in header without changing clock domains.
/// @return False if the fractional part exceeds 999999999 ns or the total overflows.
///     On failure output is unchanged.
bool SeekerTimestampNs(const SeekerEventHeader& header, std::uint64_t& output);
/// Compatibility entry point for existing camera consumers. Use SeekerTimestampNs().
bool seeker_timestamp_ns(const SeekerEventHeader& header, std::uint64_t& output);

}  // namespace camera_sdk

#endif  // SPACEMIT_CAMERA_SEEKER_PROTOCOL_H_
