/**
 * @file mahony_ahrs.h
 * @brief Mahony inertial orientation-estimation interface.
 * SPDX-License-Identifier: Apache-2.0
 */
// Preserve the namespace-qualified SDK guard across consumer include trees.
// NOLINTNEXTLINE(build/header_guard)
#ifndef SPACEMIT_CAMERA_MAHONY_AHRS_H_
// NOLINTNEXTLINE(build/header_guard)
#define SPACEMIT_CAMERA_MAHONY_AHRS_H_

#include <cstddef>
#include <cstdint>

namespace camera_sdk
{

/// Nonnegative proportional and integral gains. accel_rejection_m_s2 limits the deviation
/// from gravity accepted for tilt correction. Zero disables the deviation test.
struct AhrsConfig
{
    float kp{1.0F};
    float ki{0.0F};
    float accel_rejection_m_s2{3.0F};
    float max_dt_seconds{0.05F};
};

/// Scalar-first unit quaternion rotating body axes into the gravity-aligned world frame.
struct Quaternion
{
    float w{1.0F};
    float x{0.0F};
    float y{0.0F};
    float z{0.0F};
};

/// Estimate tilt from gravity and integrate angular velocity. Yaw has no absolute reference.
/// Serialize updates and orientation reads on each instance.
class MahonyAhrs
{
public:
    /// Start with identity orientation. The first accepted sample initializes tilt.
    /// @throws std::invalid_argument for negative gains or rejection threshold, or a
    ///     nonpositive maximum integration interval in seconds.
    explicit MahonyAhrs(AhrsConfig config = {});

    /// Process one body-frame sample with angular rates gx, gy, gz in rad/s and
    /// accelerations ax, ay, az in m/s². Supply a strictly increasing timestamp_ns.
    /// @return False for zero, repeated or backward timestamps. A gap beyond max_dt_seconds
    ///     advances the clock and clears integral feedback without integrating the gap.
    bool Update(
        float gx, float gy, float gz, float ax, float ay, float az, std::uint64_t timestamp_ns);
    /// Compatibility entry point for existing camera consumers. Use Update().
    bool update(
        float gx, float gy, float gz, float ax, float ay, float az, std::uint64_t timestamp_ns);

    /// Borrow the current orientation. Copy the quaternion to retain it across updates.
    const Quaternion& GetOrientation() const { return orientation_; }

    /// Compatibility entry point for existing camera consumers. Use GetOrientation().
    const Quaternion& orientation() const { return GetOrientation(); }

    /// Return true after the first accepted timestamp, even if the acceleration was zero.
    bool IsInitialized() const { return initialized_; }

    /// Compatibility entry point for existing camera consumers. Use IsInitialized().
    bool initialized() const { return IsInitialized(); }

private:
    float NormSquared(const float* values, std::size_t count) const;
    void InitializeFromAcceleration(float ax, float ay, float az);
    void NormalizeOrientation();

    AhrsConfig config_;
    Quaternion orientation_;
    float integral_x_{0.0F};
    float integral_y_{0.0F};
    float integral_z_{0.0F};
    std::uint64_t last_timestamp_ns_{0};
    bool initialized_{false};
};

}  // namespace camera_sdk

#endif  // SPACEMIT_CAMERA_MAHONY_AHRS_H_
