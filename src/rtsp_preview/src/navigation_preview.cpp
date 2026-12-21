/**
 * @file navigation_preview.cpp
 * @brief Collect point clouds, transforms and localization state for the map panel.
 */
#include "navigation_preview.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <deque>
#include <limits>
#include <mutex>

#include <tf2/buffer_core.h>

#include "trajectory_touch.h"

namespace rtsp_preview
{
namespace
{
using Cloud = sensor_msgs::msg::PointCloud2;
using Matrix = Eigen::Matrix<float, 4, 4, Eigen::ColMajor>;
using Stamp = builtin_interfaces::msg::Time;

Eigen::Isometry3d Pose(const geometry_msgs::msg::Transform& transform)
{
    const auto& p = transform.translation;
    const auto& q = transform.rotation;
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(p.x, p.y, p.z);
    pose.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
    return pose;
}

std::int64_t Nanoseconds(const Stamp& stamp)
{
    return static_cast<std::int64_t>(stamp.sec) * 1'000'000'000 + stamp.nanosec;
}

std::array<float, 3> Coordinates(const Eigen::Vector3d& point)
{
    return {static_cast<float>(point.x()), static_cast<float>(point.y()),
        static_cast<float>(point.z())};
}

std::optional<std::vector<float>> ReadPoints(const Cloud& cloud)
{
    if (cloud.width == 0 || cloud.height == 0)
        return std::vector<float>{};
    if (cloud.point_step < sizeof(float) ||
        static_cast<std::uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
        static_cast<std::uint64_t>(cloud.height) * cloud.row_step > cloud.data.size())
    {
        return std::nullopt;
    }
    std::array<std::uint32_t, 3> offsets{};
    const std::array<std::string, 3> names{"x", "y", "z"};
    for (std::size_t axis = 0; axis < names.size(); ++axis)
    {
        const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
            [&](const auto& candidate) { return candidate.name == names[axis]; });
        if (field == cloud.fields.end() ||
            field->datatype != sensor_msgs::msg::PointField::FLOAT32 || field->count != 1 ||
            field->offset > cloud.point_step - sizeof(float))
        {
            return std::nullopt;
        }
        offsets[axis] = field->offset;
    }
    std::vector<float> points;
    points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height * 3);
    for (std::uint32_t row = 0; row < cloud.height; ++row)
    {
        for (std::uint32_t column = 0; column < cloud.width; ++column)
        {
            const auto* raw = cloud.data.data() + static_cast<std::size_t>(row) * cloud.row_step +
                static_cast<std::size_t>(column) * cloud.point_step;
            std::array<float, 3> point{};
            for (std::size_t axis = 0; axis < point.size(); ++axis)
            {
                const auto* bytes = raw + offsets[axis];
                if (cloud.is_bigendian)
                {
                    std::uint32_t bits = 0;
                    for (std::size_t byte = 0; byte < sizeof(float); ++byte)
                    {
                        bits = (bits << 8U) | bytes[byte];
                    }
                    std::memcpy(&point[axis], &bits, sizeof(float));
                }
                else
                {
                    std::memcpy(&point[axis], bytes, sizeof(float));
                }
            }
            if (std::isfinite(point[0]) && std::isfinite(point[1]) && std::isfinite(point[2]))
            {
                points.insert(points.end(), point.begin(), point.end());
            }
        }
    }
    return points;
}

struct CloudLayer
{
    Cloud::ConstSharedPtr message;
    std::vector<float> xyz;
    Eigen::Isometry3d map_from_cloud = Eigen::Isometry3d::Identity();
    std::uint64_t revision{};
};

}  // namespace

class NavigationPreview::Implementation
{
public:
    std::optional<Eigen::Isometry3d> Transform(
        const std::string& source, const Stamp& stamp = Stamp{}) const
    {
        if (source.empty())
            return std::nullopt;
        if (source == "map")
            return Eigen::Isometry3d::Identity();
        try
        {
            const tf2::TimePoint time(std::chrono::nanoseconds(Nanoseconds(stamp)));
            return Pose(tf.lookupTransform("map", source, time).transform);
        }
        catch (const tf2::TransformException&)
        {
            return std::nullopt;
        }
    }

    bool UpdateCloud(CloudLayer& layer, const Cloud::ConstSharedPtr& message)
    {
        if (!message || message == layer.message)
            return false;
        // Keep only the newest message. Retry it on the next draw if TF is still arriving.
        const auto transform = Transform(message->header.frame_id, message->header.stamp);
        if (!transform)
            return false;
        layer.message = message;
        layer.map_from_cloud = *transform;
        layer.xyz.clear();
        if (auto points = ReadPoints(*message))
            layer.xyz = std::move(*points);
        ++layer.revision;
        return true;
    }

    tf2::BufferCore tf;
    std::atomic<State> state{State::kUnknown};
    std::mutex input_mutex;
    Cloud::ConstSharedPtr map_input, live_input, pending_live;
    NavigationScene scene;
    CloudLayer map, live;

    struct PathPoint
    {
        Eigen::Vector3d position;
        bool starts_segment;
    };

    std::deque<PathPoint> path;
    Clock::time_point last_pose_time{};
};

NavigationPreview::NavigationPreview() : impl_(std::make_unique<Implementation>()) {}

NavigationPreview::~NavigationPreview() = default;

void NavigationPreview::SetTransform(
    const geometry_msgs::msg::TransformStamped& transform, bool is_static)
{
    impl_->tf.setTransform(transform, "navigation_preview", is_static);
}

void NavigationPreview::SetCloud(Cloud::ConstSharedPtr cloud, bool is_static)
{
    std::lock_guard<std::mutex> lock(impl_->input_mutex);
    (is_static ? impl_->map_input : impl_->live_input) = std::move(cloud);
}

void NavigationPreview::SetState(const std::string& status)
{
    const auto prefix = status.substr(0, status.find(':'));
    const auto state = prefix == "LOCALIZED" ? State::kLocalized
        : prefix == "STALE"                  ? State::kStale
        : prefix == "UNLOCALIZED"            ? State::kUnlocalized
                                            : State::kUnknown;
    impl_->state.store(state, std::memory_order_relaxed);
}

NavigationPreview::Display NavigationPreview::Sample(
    int width, int height, const TrajectoryView& view, Clock::time_point now)
{
    auto& p = *impl_;
    Cloud::ConstSharedPtr map, live;
    {
        std::lock_guard<std::mutex> lock(p.input_mutex);
        map = p.map_input;
        live = p.live_input;
    }
    if (p.UpdateCloud(p.map, map))
    {
        p.scene = {};
        if (!p.map.xyz.empty())
        {
            p.scene.minimum.fill(std::numeric_limits<float>::infinity());
            p.scene.maximum.fill(-std::numeric_limits<float>::infinity());
            const auto map_from_cloud = p.map.map_from_cloud.cast<float>();
            for (std::size_t i = 0; i < p.map.xyz.size(); i += 3)
            {
                const Eigen::Vector3f point =
                    map_from_cloud * Eigen::Map<const Eigen::Vector3f>(p.map.xyz.data() + i);
                for (std::size_t axis = 0; axis < 3; ++axis)
                {
                    p.scene.minimum[axis] = std::min(p.scene.minimum[axis], point[axis]);
                    p.scene.maximum[axis] = std::max(p.scene.maximum[axis], point[axis]);
                }
            }
        }
    }
    // Occupancy may arrive just ahead of the TF with its timestamp. Keep one
    // previous snapshot so a faster publisher cannot starve the renderer.
    if (!p.UpdateCloud(p.live, live) && live != p.live.message)
    {
        p.UpdateCloud(p.live, p.pending_live);
    }
    p.pending_live = std::move(live);

    const auto projection = MakeNavigationProjection(p.scene, width, height, view);
    Display result{{projection, projection, {120, 128, 128}, {213, 91, 93}},
        p.Transform("base_link"), p.state.load(std::memory_order_relaxed), p.map.xyz.size() / 3,
        p.live.xyz.size() / 3, &p.map.xyz, p.map.revision, p.live.revision};
    const Eigen::Map<const Matrix> clip_from_map(projection.data());
    Eigen::Map<Matrix>(result.clouds.clip_from_map_points.data()) =
        clip_from_map * p.map.map_from_cloud.matrix().cast<float>();
    Eigen::Map<Matrix>(result.clouds.clip_from_live.data()) =
        clip_from_map * p.live.map_from_cloud.matrix().cast<float>();
    result.clouds.live_points = &p.live.xyz;
    result.clouds.show_map = !p.map.xyz.empty();
    result.clouds.show_live = !p.live.xyz.empty();
    if (result.map_from_base)
    {
        const Eigen::Vector3d position = result.map_from_base->translation();
        const bool starts_segment = now - p.last_pose_time > std::chrono::seconds(1);
        if (p.path.empty() || (p.path.back().position - position).squaredNorm() > 0.01)
        {
            p.path.push_back({position, starts_segment});
            if (p.path.size() > 600)
                p.path.pop_front();
        }
        p.last_pose_time = now;
    }
    return result;
}

void NavigationPreview::DrawPath(
    TrajectoryMesh& mesh, const Display& display, int width, int height) const
{
    const auto project = [&](const Eigen::Vector3d& point)
    {
        return ProjectNavigationPoint(
            display.clouds.clip_from_map, Coordinates(point), width, height);
    };
    constexpr YuvColor kTrail{180, 92, 139};
    constexpr YuvColor kBase{222, 60, 163};
    const auto& path = impl_->path;
    for (std::size_t index = 1; index < path.size(); ++index)
    {
        if (path[index].starts_segment)
            continue;
        const auto from = project(path[index - 1].position);
        const auto to = project(path[index].position);
        mesh.Line(from[0], from[1], to[0], to[1], 2.0F, kTrail);
    }
    if (!display.map_from_base)
        return;
    const auto& pose = *display.map_from_base;
    const auto origin = project(pose.translation());
    const auto forward = project(pose * Eigen::Vector3d::UnitX());
    const float dx = forward[0] - origin[0];
    const float dy = forward[1] - origin[1];
    const float norm = std::hypot(dx, dy);
    mesh.Rectangle(origin[0] - 4, origin[1] - 4, 8, 8, kBase);
    if (norm > 0.1F)
    {
        const float x = dx / norm, y = dy / norm;
        const float tip_x = origin[0] + 23.0F * x, tip_y = origin[1] + 23.0F * y;
        mesh.Line(origin[0], origin[1], tip_x, tip_y, 3.0F, kBase);
        mesh.Line(tip_x, tip_y, tip_x - 8 * x + 5 * y, tip_y - 8 * y - 5 * x, 3, kBase);
        mesh.Line(tip_x, tip_y, tip_x - 8 * x - 5 * y, tip_y - 8 * y + 5 * x, 3, kBase);
    }
}

}  // namespace rtsp_preview
