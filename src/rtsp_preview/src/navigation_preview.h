/**
 * @file navigation_preview.h
 * @brief Collect point clouds, transforms and localization state for the map panel.
 */
#ifndef NAVIGATION_PREVIEW_H
#define NAVIGATION_PREVIEW_H

#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include <Eigen/Geometry>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "navigation_scene.h"
#include "trajectory_gles.h"

namespace rtsp_preview
{

class NavigationPreview
{
public:
    using Clock = std::chrono::steady_clock;
    enum class State
    {
        kUnknown,
        kUnlocalized,
        kLocalized,
        kStale
    };

    struct Display
    {
        TrajectoryCloudView clouds;
        std::optional<Eigen::Isometry3d> map_from_base;
        State state;
        std::size_t map_points;
        std::size_t live_points;
        const std::vector<float>* map_xyz;
        std::uint64_t map_revision;
        std::uint64_t live_revision;
    };

    NavigationPreview();
    ~NavigationPreview();
    void SetTransform(const geometry_msgs::msg::TransformStamped& transform, bool is_static);
    void SetCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud, bool is_static);
    void SetState(const std::string& state);
    Display Sample(int width, int height, const TrajectoryView& view, Clock::time_point now);
    void DrawPath(TrajectoryMesh& mesh, const Display& display, int width, int height) const;

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

}  // namespace rtsp_preview

#endif  // NAVIGATION_PREVIEW_H
