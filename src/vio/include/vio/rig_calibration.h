/**
 * @file rig_calibration.h
 * @brief Validate Kalibr camera and IMU calibration and construct a VSLAM rig.
 */
#ifndef RIG_CALIBRATION_H
#define RIG_CALIBRATION_H

#include <spacemit_vslam.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <spacemit_camera/kalibr_time_alignment.h>

// Kalibr stereo(-inertial) calibration as the rig the VSLAM session consumes.
// The body frame is the physical left camera, so every pose the session
// reports as "body" is a left-camera pose.
namespace vio
{
namespace localization = spacemit_vslam::localization;

inline std::array<double, 16> LoadCalibrationMatrix(const YAML::Node& node, const std::string& name)
{
    if (!node || !node.IsSequence() || node.size() != 4)
    {
        throw std::runtime_error(name + " must be a 4x4 matrix");
    }
    std::array<double, 16> matrix{};
    for (std::size_t row = 0; row < 4; ++row)
    {
        if (!node[row].IsSequence() || node[row].size() != 4)
        {
            throw std::runtime_error(name + " must be a 4x4 matrix");
        }
        for (std::size_t column = 0; column < 4; ++column)
        {
            matrix[row * 4 + column] = node[row][column].as<double>();
        }
    }
    return matrix;
}

inline std::array<double, 16> InvertRigidTransform(const std::array<double, 16>& input)
{
    std::array<double, 16> output{input[0], input[4], input[8], 0.0, input[1], input[5], input[9],
        0.0, input[2], input[6], input[10], 0.0, 0.0, 0.0, 0.0, 1.0};
    output[3] = -(output[0] * input[3] + output[1] * input[7] + output[2] * input[11]);
    output[7] = -(output[4] * input[3] + output[5] * input[7] + output[6] * input[11]);
    output[11] = -(output[8] * input[3] + output[9] * input[7] + output[10] * input[11]);
    return output;
}

inline Eigen::Matrix3f RotationFromMatrix(const std::array<double, 16>& matrix)
{
    Eigen::Matrix3f rotation;
    for (int row = 0; row < 3; ++row)
    {
        for (int column = 0; column < 3; ++column)
        {
            rotation(row, column) = static_cast<float>(matrix[row * 4 + column]);
        }
    }
    return rotation;
}

inline localization::Pose PoseFromMatrix(const std::array<double, 16>& matrix)
{
    const Eigen::Matrix3f rotation = RotationFromMatrix(matrix);
    const Eigen::Quaternionf quaternion(rotation);
    const Eigen::Quaternionf normalized = quaternion.normalized();
    localization::Pose pose;
    pose.orientation_xyzw = {normalized.x(), normalized.y(), normalized.z(), normalized.w()};
    pose.translation_m = {static_cast<float>(matrix[3]), static_cast<float>(matrix[7]),
        static_cast<float>(matrix[11])};
    return pose;
}

inline localization::CameraCalibration LoadCameraCalibration(
    const YAML::Node& node, const std::string& name, int output_width, int output_height)
{
    if (!node || !node["camera_model"] || !node["distortion_model"])
    {
        throw std::runtime_error(name + " is missing camera model fields");
    }
    const std::string model = node["camera_model"].as<std::string>();
    const std::string distortion_model = node["distortion_model"].as<std::string>();
    if (model != "pinhole")
    {
        throw std::runtime_error(name + ": only pinhole cameras are supported");
    }
    const auto intrinsics = node["intrinsics"].as<std::vector<float>>();
    const auto resolution = node["resolution"].as<std::vector<int>>();
    const auto distortion = node["distortion_coeffs"].as<std::vector<float>>();
    if (intrinsics.size() != 4 || resolution.size() != 2)
    {
        throw std::runtime_error("invalid " + name + " intrinsics or resolution");
    }

    if ((output_width == 0) != (output_height == 0) || output_width < 0 || output_height < 0)
    {
        throw std::runtime_error("image_width and image_height must both be zero or positive");
    }
    if (output_width == 0)
    {
        output_width = resolution[0];
        output_height = resolution[1];
    }
    const float scale_x = static_cast<float>(output_width) / static_cast<float>(resolution[0]);
    const float scale_y = static_cast<float>(output_height) / static_cast<float>(resolution[1]);

    localization::CameraCalibration camera;
    camera.intrinsics.image = {output_width, output_height};
    camera.intrinsics.focal_length_px = {intrinsics[0] * scale_x, intrinsics[1] * scale_y};
    camera.intrinsics.principal_point_px = {intrinsics[2] * scale_x, intrinsics[3] * scale_y};
    if (distortion_model == "radtan")
    {
        if (distortion.size() < 4)
        {
            throw std::runtime_error(name + ": radtan requires four coefficients");
        }
        camera.distortion.model = localization::LensDistortion::Model::kRadtan;
        camera.distortion.coefficients = {distortion[0], distortion[1], distortion[2],
            distortion[3], distortion.size() > 4 ? distortion[4] : 0.0F};
    }
    else if (distortion_model == "equidistant")
    {
        if (distortion.size() != 4)
        {
            throw std::runtime_error(name + ": equidistant requires four coefficients");
        }
        camera.distortion.model = localization::LensDistortion::Model::kEquidistant;
        camera.distortion.coefficients = distortion;
    }
    else
    {
        throw std::runtime_error(name + ": unsupported distortion model " + distortion_model);
    }
    return camera;
}

struct LoadedRig
{
    localization::RigCalibration rig;
    camera_sdk::KalibrTimeAlignment time_alignment;
    Eigen::Matrix3f rig_from_imu = Eigen::Matrix3f::Identity();
    std::string imu_calibration_source = "disabled";
    float imu_yaml_update_rate_hz = 0.0F;
};

struct ImuNoiseCalibration
{
    float gyroscope_noise_density = 1.6968e-4F;
    float gyroscope_random_walk = 1.9393e-5F;
    float accelerometer_noise_density = 2.0e-3F;
    float accelerometer_random_walk = 3.0e-3F;
    float update_rate_hz = 0.0F;
    std::string source = "built-in EuRoC defaults";
};

inline float LoadPositiveScalar(const YAML::Node& node, const std::string& name)
{
    if (!node)
    {
        throw std::runtime_error("IMU calibration is missing " + name);
    }
    const float value = node.as<float>();
    if (!std::isfinite(value) || !(value > 0.0F))
    {
        throw std::runtime_error("IMU calibration " + name + " must be finite and positive");
    }
    return value;
}

inline ImuNoiseCalibration LoadImuNoiseCalibration(const std::string& path)
{
    ImuNoiseCalibration calibration;
    if (path.empty())
    {
        return calibration;
    }

    const YAML::Node root = YAML::LoadFile(path);
    const YAML::Node imu = root["imu0"];
    if (!imu || !imu.IsMap())
    {
        throw std::runtime_error("IMU Kalibr file requires an imu0 mapping");
    }
    calibration.gyroscope_noise_density =
        LoadPositiveScalar(imu["gyroscope_noise_density"], "imu0.gyroscope_noise_density");
    calibration.gyroscope_random_walk =
        LoadPositiveScalar(imu["gyroscope_random_walk"], "imu0.gyroscope_random_walk");
    calibration.accelerometer_noise_density =
        LoadPositiveScalar(imu["accelerometer_noise_density"], "imu0.accelerometer_noise_density");
    calibration.accelerometer_random_walk =
        LoadPositiveScalar(imu["accelerometer_random_walk"], "imu0.accelerometer_random_walk");
    if (imu["update_rate"])
    {
        calibration.update_rate_hz = LoadPositiveScalar(imu["update_rate"], "imu0.update_rate");
    }
    calibration.source = path;
    return calibration;
}

inline LoadedRig LoadRigCalibration(const std::string& path, bool use_imu, int output_width,
    int output_height, float imu_frequency_hz, const std::string& imu_calibration_file)
{
    const YAML::Node root = YAML::LoadFile(path);
    const YAML::Node cam0 = root["cam0"];
    const YAML::Node cam1 = root["cam1"];
    if (!cam0 || !cam1 || !cam1["T_cn_cnm1"])
    {
        throw std::runtime_error("stereo Kalibr file requires cam0, cam1 and T_cn_cnm1");
    }

    localization::CameraCalibration left =
        LoadCameraCalibration(cam0, "cam0", output_width, output_height);
    localization::CameraCalibration right =
        LoadCameraCalibration(cam1, "cam1", output_width, output_height);
    if (left.intrinsics.image.width_px != right.intrinsics.image.width_px ||
        left.intrinsics.image.height_px != right.intrinsics.image.height_px)
    {
        throw std::runtime_error("stereo camera resolutions differ");
    }
    left.body_from_camera = localization::Pose{};
    right.body_from_camera = PoseFromMatrix(
        InvertRigidTransform(LoadCalibrationMatrix(cam1["T_cn_cnm1"], "cam1.T_cn_cnm1")));

    LoadedRig loaded;
    loaded.rig.cameras = {std::move(left), std::move(right)};
    if (use_imu)
    {
        if (!cam0["T_cam_imu"])
        {
            throw std::runtime_error("IMU mode requires cam0.T_cam_imu");
        }
        if (cam0["timeshift_cam_imu"])
            loaded.time_alignment =
                camera_sdk::KalibrTimeAlignment(cam0["timeshift_cam_imu"].as<double>());
        const auto cam_from_imu = LoadCalibrationMatrix(cam0["T_cam_imu"], "cam0.T_cam_imu");
        const ImuNoiseCalibration noise = LoadImuNoiseCalibration(imu_calibration_file);
        localization::InertialCalibration imu;
        imu.body_from_sensor = PoseFromMatrix(cam_from_imu);
        loaded.rig_from_imu = RotationFromMatrix(cam_from_imu);
        imu.angular_noise.white_noise_density = noise.gyroscope_noise_density;
        imu.angular_noise.bias_random_walk = noise.gyroscope_random_walk;
        imu.linear_noise.white_noise_density = noise.accelerometer_noise_density;
        imu.linear_noise.bias_random_walk = noise.accelerometer_random_walk;
        imu.sample_rate_hz = imu_frequency_hz;
        loaded.rig.inertial_sensors.push_back(imu);
        loaded.imu_calibration_source = noise.source;
        loaded.imu_yaml_update_rate_hz = noise.update_rate_hz;
    }
    return loaded;
}
}  // namespace vio

#endif  // RIG_CALIBRATION_H
