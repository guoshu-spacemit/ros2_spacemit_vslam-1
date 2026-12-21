/**
 * @file navigation_scene.cpp
 * @brief Project navigation data into the video panel.
 */
#include "navigation_scene.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "trajectory_touch.h"

namespace rtsp_preview
{
namespace
{

float Dot(const std::array<float, 3>& left, const std::array<float, 3>& right)
{
    return left[0] * right[0] + left[1] * right[1] + left[2] * right[2];
}

float ProjectedRadius(const std::array<float, 3>& axis, const std::array<float, 3>& radius)
{
    return std::abs(axis[0]) * radius[0] + std::abs(axis[1]) * radius[1] +
        std::abs(axis[2]) * radius[2];
}

}  // namespace

std::array<float, 16> MakeNavigationProjection(
    const NavigationScene& scene, int width, int height, const TrajectoryView& view)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("Navigation projection requires positive panel dimensions");
    constexpr float kInitialAzimuth = -0.36F;
    constexpr float kInitialElevation = 0.96F;
    constexpr float kMinimumElevation = 0.12F;
    constexpr float kMaximumElevation = 1.57F;
    constexpr float kScreenPadding = 1.12F;
    constexpr float kMinimumHalfExtent = 0.5F;
    const float azimuth = kInitialAzimuth + static_cast<float>(view.azimuth);
    const float elevation =
        std::clamp(kInitialElevation + static_cast<float>(view.elevation_offset), kMinimumElevation,
            kMaximumElevation);
    const float cos_azimuth = std::cos(azimuth);
    const float sin_azimuth = std::sin(azimuth);
    const float cos_elevation = std::cos(elevation);
    const float sin_elevation = std::sin(elevation);
    const std::array<float, 3> horizontal{cos_azimuth, -sin_azimuth, 0.0F};
    const std::array<float, 3> vertical{
        sin_azimuth * sin_elevation, cos_azimuth * sin_elevation, cos_elevation};
    const std::array<float, 3> depth{
        -sin_azimuth * cos_elevation, -cos_azimuth * cos_elevation, sin_elevation};
    std::array<float, 3> center{};
    std::array<float, 3> radius{};
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        center[axis] = 0.5F * scene.minimum[axis] + 0.5F * scene.maximum[axis];
        radius[axis] = 0.5F * scene.maximum[axis] - 0.5F * scene.minimum[axis];
    }
    const float aspect = static_cast<float>(width) / static_cast<float>(height);
    const float half_height = kScreenPadding *
        std::max({ProjectedRadius(horizontal, radius) / aspect, ProjectedRadius(vertical, radius),
            kMinimumHalfExtent});
    const float scale_x = 1.0F / (aspect * half_height);
    const float scale_y = 1.0F / half_height;
    // Depth has extra room for current scan points beyond the static map's height.
    const float scale_z = 0.1F / std::max(ProjectedRadius(depth, radius), kMinimumHalfExtent);
    return {horizontal[0] * scale_x, vertical[0] * scale_y, depth[0] * scale_z, 0.0F,
        horizontal[1] * scale_x, vertical[1] * scale_y, depth[1] * scale_z, 0.0F,
        horizontal[2] * scale_x, vertical[2] * scale_y, depth[2] * scale_z, 0.0F,
        -Dot(horizontal, center) * scale_x, -Dot(vertical, center) * scale_y,
        -Dot(depth, center) * scale_z, 1.0F};
}

std::array<float, 2> ProjectNavigationPoint(const std::array<float, 16>& projection,
    const std::array<float, 3>& point, int width, int height)
{
    const float clip_x = projection[0] * point[0] + projection[4] * point[1] +
        projection[8] * point[2] + projection[12];
    const float clip_y = projection[1] * point[0] + projection[5] * point[1] +
        projection[9] * point[2] + projection[13];
    return {(clip_x + 1.0F) * 0.5F * static_cast<float>(width),
        (1.0F - clip_y) * 0.5F * static_cast<float>(height)};
}

}  // namespace rtsp_preview
