/**
 * @file kalibr_calibration.h
 * @brief Kalibr stereo-camera calibration data and loading interface.
 * SPDX-License-Identifier: Apache-2.0
 */
// Preserve the namespace-qualified SDK guard across consumer include trees.
// NOLINTNEXTLINE(build/header_guard)
#ifndef SPACEMIT_CAMERA_KALIBR_CALIBRATION_H_
// NOLINTNEXTLINE(build/header_guard)
#define SPACEMIT_CAMERA_KALIBR_CALIBRATION_H_

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace camera_sdk
{

/// Row-major homogeneous transform with a 3D translation in metres.
using Transform4d = std::array<double, 16>;

/// Calibration for one pinhole camera. Intrinsics are fx, fy, cx, cy in pixels, and resolution
/// is width followed by height. The four coefficients follow the selected distortion model.
struct KalibrCamera
{
    std::string name;
    std::string camera_model;
    std::string distortion_model;
    std::string rostopic;
    std::array<double, 4> intrinsics{};
    std::vector<double> distortion_coeffs;
    std::array<int, 2> resolution{};
    /// Transform from the IMU frame to this camera frame.
    std::optional<Transform4d> t_cam_imu;
    /// Transform from the previous camera to this camera.
    std::optional<Transform4d> t_cn_cnm1;
    /// Signed offset in seconds added to camera time to obtain IMU time.
    std::optional<double> timeshift_cam_imu;
};

/// Owned cameras in numeric order, starting at cam0.
struct KalibrCalibration
{
    std::vector<KalibrCamera> cameras;

    /// Return true if at least one camera provides a camera-from-IMU transform.
    bool HasImuExtrinsics() const;
    /// Compatibility entry point for existing camera consumers. Use HasImuExtrinsics().
    bool has_imu_extrinsics() const;
};

/// Load a Kalibr YAML file from path with contiguous camN entries.
/// @return Pinhole cameras with four radtan or equidistant distortion coefficients each.
/// @throws std::runtime_error for file errors, unsupported models or invalid dimensions.
///     Malformed scalar fields may also propagate conversion errors.
KalibrCalibration LoadKalibrCalibration(const std::string& path);
/// Compatibility entry point for existing camera consumers. Use LoadKalibrCalibration().
KalibrCalibration load_kalibr_calibration(const std::string& path);

}  // namespace camera_sdk

#endif  // SPACEMIT_CAMERA_KALIBR_CALIBRATION_H_
