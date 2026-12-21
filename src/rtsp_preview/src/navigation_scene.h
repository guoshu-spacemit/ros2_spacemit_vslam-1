/**
 * @file navigation_scene.h
 * @brief Project navigation data into the video panel.
 */
#ifndef NAVIGATION_SCENE_H
#define NAVIGATION_SCENE_H

#include <array>

namespace rtsp_preview
{

struct TrajectoryView;

struct NavigationScene
{
    std::array<float, 3> minimum{-3.0F, -3.0F, -1.0F};
    std::array<float, 3> maximum{3.0F, 3.0F, 1.0F};
};

/** Return a column-major orthographic matrix that fits the map in the current view. */
std::array<float, 16> MakeNavigationProjection(
    const NavigationScene& scene, int width, int height, const TrajectoryView& view);

/** Project a world point to panel pixels, with origin at the upper left. */
std::array<float, 2> ProjectNavigationPoint(const std::array<float, 16>& projection,
    const std::array<float, 3>& point, int width, int height);

}  // namespace rtsp_preview

#endif  // NAVIGATION_SCENE_H
