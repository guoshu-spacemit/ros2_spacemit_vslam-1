// Decode and validate Seeker event wire messages.

#include "spacemit_camera/seeker_protocol.h"

#include <cstring>
#include <limits>

namespace camera_sdk
{
namespace
{

std::uint64_t ReadLe(const std::uint8_t* data, std::size_t size)
{
    std::uint64_t value = 0;
    for (std::size_t i = 0; i < size; ++i)
    {
        value |= static_cast<std::uint64_t>(data[i]) << (8 * i);
    }
    return value;
}

double ReadDouble(const std::uint8_t* data)
{
    static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559,
        "Seeker requires IEEE 754 binary64");
    const auto bits = ReadLe(data, 8);
    double value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

template <std::size_t N> void ReadArray(const std::uint8_t* data, std::array<double, N>& values)
{
    for (std::size_t i = 0; i < N; ++i)
        values[i] = ReadDouble(data + i * 8);
}

bool Fail(std::string* error, const char* message)
{
    if (error)
        *error = message;
    return false;
}

}  // namespace

bool DecodeSeekerEvent(const std::uint8_t* data, std::size_t size, SeekerEvent& output,
    std::string* error, SeekerEnvelopePolicy policy)
{
    if (!data || size < 8)
        return Fail(error, "truncated Seeker envelope");
    const auto type = static_cast<SeekerEventType>(ReadLe(data + 4, 4));
    const bool legacy = policy == SeekerEnvelopePolicy::kAllowLegacyZero && data[0] == 0 &&
        data[1] == 0 &&
        (type == SeekerEventType::kSensorCustom || type == SeekerEventType::kUvcInfo);
    if (!legacy && data[0] != 1)
        return Fail(error, "unsupported Seeker protocol version");
    // A response can retain the command kind; preserve it for the caller.
    if (!legacy && (data[1] < 1 || data[1] > 3))
        return Fail(error, "invalid Seeker protocol type");
    std::size_t minimum = 0;
    switch (type)
    {
    case SeekerEventType::kUvcInfo:
        minimum = 40;
        break;
    case SeekerEventType::kSensorCustom:
        minimum = 456;
        break;
    case SeekerEventType::kCameraCalibration:
        minimum = kSeekerEventWireSize;
        break;
    default:
        return Fail(error, "unsupported Seeker event type");
    }
    if (size != minimum && size != kSeekerEventWireSize)
    {
        return Fail(error, "invalid Seeker message length");
    }

    SeekerEvent decoded;
    decoded.protocol_version = data[0];
    decoded.protocol_type = data[1];
    decoded.type = type;
    const auto* payload = data + 8;
    decoded.header.seconds = ReadLe(payload + 8, 8);
    decoded.header.nanoseconds = ReadLe(payload + 16, 8);
    decoded.header.sequence = static_cast<std::uint32_t>(ReadLe(payload + 24, 4));
    if (type == SeekerEventType::kCameraCalibration)
    {
        auto& calibration = decoded.calibration;
        calibration.calibration_flag = ReadLe(payload + 32, 8);
        calibration.fx = static_cast<std::uint32_t>(ReadLe(payload + 40, 4));
        calibration.fy = static_cast<std::uint32_t>(ReadLe(payload + 44, 4));
        for (std::size_t i = 0; i < calibration.cameras.size(); ++i)
        {
            const auto* camera = payload + 48 + i * 205;
            auto& value = calibration.cameras[i];
            value.camera_id = camera[0];
            value.model = static_cast<std::uint32_t>(ReadLe(camera + 1, 4));
            ReadArray(camera + 5, value.camera_from_imu);
            ReadArray(camera + 61, value.camera_from_previous);
            ReadArray(camera + 117, value.distortion);
            value.xi = ReadDouble(camera + 157);
            value.fx = ReadDouble(camera + 165);
            value.fy = ReadDouble(camera + 173);
            value.cx = ReadDouble(camera + 181);
            value.cy = ReadDouble(camera + 189);
            value.width = static_cast<std::uint32_t>(ReadLe(camera + 197, 4));
            value.height = static_cast<std::uint32_t>(ReadLe(camera + 201, 4));
        }
    }
    else if (type == SeekerEventType::kSensorCustom)
    {
        auto& sensor = decoded.sensor;
        sensor.valid_flags = ReadLe(payload + 32, 8);
        ReadArray(payload + 40, sensor.orientation_wxyz);
        ReadArray(payload + 72, sensor.orientation_covariance);
        ReadArray(payload + 144, sensor.angular_velocity);
        ReadArray(payload + 168, sensor.angular_velocity_covariance);
        ReadArray(payload + 240, sensor.linear_acceleration);
        ReadArray(payload + 264, sensor.linear_acceleration_covariance);
        ReadArray(payload + 336, sensor.magnetic_field);
        ReadArray(payload + 360, sensor.magnetic_field_covariance);
        sensor.pressure = ReadDouble(payload + 432);
        sensor.temperature = ReadDouble(payload + 440);
    }
    output = decoded;
    if (error)
        error->clear();
    return true;
}

bool decode_seeker_event(const std::uint8_t* data, std::size_t size, SeekerEvent& output,
    std::string* error, SeekerEnvelopePolicy policy)
{
    return DecodeSeekerEvent(data, size, output, error, policy);
}

std::array<std::uint8_t, kSeekerEventWireSize> MakeSeekerCameraCalibrationRequest()
{
    std::array<std::uint8_t, kSeekerEventWireSize> request{};
    request[0] = 1;
    request[1] = 2;
    const auto type = static_cast<std::uint32_t>(SeekerEventType::kCameraCalibration);
    for (std::size_t i = 0; i < 4; ++i)
        request[4 + i] = static_cast<std::uint8_t>(type >> (8 * i));
    return request;
}

std::array<std::uint8_t, kSeekerEventWireSize> make_seeker_camera_calibration_request()
{
    return MakeSeekerCameraCalibrationRequest();
}

bool SeekerTimestampNs(const SeekerEventHeader& header, std::uint64_t& output)
{
    constexpr std::uint64_t kBillion = 1000000000;
    if (header.nanoseconds >= kBillion ||
        header.seconds >
            (std::numeric_limits<std::uint64_t>::max() - header.nanoseconds) / kBillion)
    {
        return false;
    }
    output = header.seconds * kBillion + header.nanoseconds;
    return true;
}

bool seeker_timestamp_ns(const SeekerEventHeader& header, std::uint64_t& output)
{
    return SeekerTimestampNs(header, output);
}

}  // namespace camera_sdk
