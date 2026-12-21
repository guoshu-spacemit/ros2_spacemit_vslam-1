/**
 * @file vio_trajectory_panel.cpp
 * @brief Build a gravity-aligned trajectory from VIO poses for the preview.
 */
#include "vio_trajectory_panel.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace rtsp_preview
{
namespace
{

using Vec3 = Eigen::Vector3d;
using Vec2 = Eigen::Vector2d;

constexpr int kPlotWidth = VioTrajectoryPanel::kWidth / 2;
constexpr int kPlotHeight = VioTrajectoryPanel::kHeight / 2;
constexpr int kPlotTop = 38;
constexpr double kNear = 0.15;
constexpr double kFocal = 195.0;
constexpr std::int64_t kTrailDurationNs = 60'000'000'000;
constexpr std::int64_t kBreakGapNs = 1'000'000'000;
constexpr std::size_t kTrailCapacity = 1200;

constexpr YuvColor kGrid{43, 132, 124};
constexpr YuvColor kMajorGrid{55, 134, 124};
constexpr YuvColor kPast{108, 148, 84};
constexpr YuvColor kRecent{175, 143, 63};
constexpr YuvColor kGlow{65, 143, 100};
constexpr YuvColor kBody{157, 139, 73};
constexpr YuvColor kNose{223, 111, 82};
constexpr YuvColor kOrigin{154, 144, 121};

class Tile
{
public:
    explicit Tile(TrajectoryMesh& mesh) : mesh_(mesh) {}

    void Line(Vec2 first, Vec2 last, YuvColor color, bool thick)
    {
        if (!first.allFinite() || !last.allFinite())
            return;
        const Vec2 delta = last - first;
        double begin = 0.0;
        double end = 1.0;
        const auto clip = [&](double p, double q)
        {
            if (p == 0.0)
                return q >= 0.0;
            const double t = q / p;
            if (p < 0.0)
                begin = std::max(begin, t);
            else
                end = std::min(end, t);
            return begin <= end;
        };
        if (!clip(-delta.x(), first.x() - 1) || !clip(delta.x(), kPlotWidth - 2 - first.x()) ||
            !clip(-delta.y(), first.y() - kPlotTop) ||
            !clip(delta.y(), kPlotHeight - 2 - first.y()))
            return;
        last = first + end * delta;
        first += begin * delta;
        mesh_.Line(
            2 * first.x(), 2 * first.y(), 2 * last.x(), 2 * last.y(), thick ? 4.0F : 2.0F, color);
    }

private:
    TrajectoryMesh& mesh_;
};

struct View
{
    Vec3 eye;
    Vec3 forward;
    Vec3 right;
    Vec3 up;

    Vec3 Camera(const Vec3& point) const
    {
        const Vec3 ray = point - eye;
        return {right.dot(ray), up.dot(ray), forward.dot(ray)};
    }

    static Vec2 Project(const Vec3& point)
    {
        return {kPlotWidth * 0.5 + kFocal * point.x() / point.z(),
            kPlotHeight * 0.57 - kFocal * point.y() / point.z()};
    }

    void Line(
        Tile& tile, const Vec3& first, const Vec3& last, YuvColor color, bool thick = false) const
    {
        Vec3 a = Camera(first);
        Vec3 b = Camera(last);
        if (a.z() < kNear && b.z() < kNear)
            return;
        if (a.z() < kNear)
            a += ((kNear - a.z()) / (b.z() - a.z())) * (b - a).eval();
        if (b.z() < kNear)
            b += ((kNear - b.z()) / (a.z() - b.z())) * (a - b).eval();
        tile.Line(Project(a), Project(b), color, thick);
    }
};

Vec3 Horizontal(const Vec3& direction, const Vec3& up)
{
    return direction - direction.dot(up) * up;
}

}  // namespace

VioTrajectoryPanel::VioTrajectoryPanel(
    Eigen::Vector3d base_from_left_translation, Eigen::Quaterniond base_from_left_rotation)
    : base_from_left_translation_(base_from_left_translation)
{
    if (!base_from_left_translation.allFinite() || !base_from_left_rotation.coeffs().allFinite() ||
        base_from_left_rotation.norm() < 1e-6)
    {
        throw std::invalid_argument("invalid VIO trajectory camera mounting transform");
    }
    left_from_base_rotation_ = base_from_left_rotation.normalized().conjugate();
}

void VioTrajectoryPanel::UpdatePose(const std::string& world_frame, std::int64_t timestamp_ns,
    const Vec3& position, const Eigen::Quaterniond& orientation, bool new_publisher)
{
    if (world_frame.empty() || timestamp_ns <= 0 || !position.allFinite() ||
        !orientation.coeffs().allFinite() || orientation.norm() < 1e-6)
        return;
    const Eigen::Quaterniond world_from_base = orientation.normalized() * left_from_base_rotation_;
    const Pose current{
        position - world_from_base * base_from_left_translation_, world_from_base, timestamp_ns};
    std::lock_guard<std::mutex> lock(mutex_);
    if (pose_ &&
        (new_publisher || world_frame_ != world_frame || timestamp_ns < pose_->timestamp_ns))
    {
        pose_.reset();
        first_pose_.reset();
        points_.clear();
        up_.reset();
    }
    if (pose_ && timestamp_ns == pose_->timestamp_ns)
        return;
    world_frame_ = world_frame;
    if (!first_pose_)
        first_pose_ = current;
    const bool gap = pose_ && timestamp_ns - pose_->timestamp_ns > kBreakGapNs;
    while (!points_.empty() && timestamp_ns - points_.front().timestamp_ns > kTrailDurationNs)
    {
        points_.pop_front();
    }
    if (points_.empty() || gap ||
        (current.position - points_.back().position).squaredNorm() > 0.025 * 0.025)
    {
        points_.push_back({current.position, timestamp_ns, gap});
        if (points_.size() > kTrailCapacity)
            points_.pop_front();
    }
    pose_ = current;
    received_at_ = Clock::now();
}

void VioTrajectoryPanel::UpdateGravity(const std::string& world_frame, const Vec3& gravity)
{
    if (!gravity.allFinite() || gravity.norm() < 1e-3)
        return;
    const Vec3 up = -gravity.normalized();
    std::lock_guard<std::mutex> lock(mutex_);
    if (up_ && gravity_frame_ == world_frame && up.dot(*up_) > 0.8)
    {
        up_ = (0.15 * up + 0.85 * *up_).normalized();
    }
    else
    {
        up_ = up;
    }
    gravity_frame_ = world_frame;
}

VioTrajectoryPanel::DisplayStatus VioTrajectoryPanel::Draw(
    TrajectoryMesh& mesh, Clock::time_point now, const TrajectoryView& orbit) const
{
    Pose first;
    Pose latest;
    Vec3 up;
    bool stale;
    std::vector<Point> points;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!pose_ || !first_pose_)
            return {};
        first = *first_pose_;
        latest = *pose_;
        up = (up_ && gravity_frame_ == world_frame_) ? *up_ : first.orientation * Vec3::UnitZ();
        stale = now - received_at_ > std::chrono::seconds(1);
        points.assign(points_.begin(), points_.end());
    }
    Vec3 initial_heading = Horizontal(first.orientation * Vec3::UnitX(), up);
    if (initial_heading.squaredNorm() < 1e-6)
        initial_heading = up.unitOrthogonal();
    initial_heading.normalize();
    const Vec3 initial_left = up.cross(initial_heading);
    Vec3 heading = Horizontal(latest.orientation * Vec3::UnitX(), up);
    if (heading.squaredNorm() < 1e-6)
        heading = initial_heading;
    heading.normalize();
    const Vec3 left = up.cross(heading);

    const double elevation = std::atan2(3.7, 4.4) + orbit.elevation_offset;
    const double distance = std::hypot(4.4, 3.7);
    const Vec3 back = -std::cos(orbit.azimuth) * heading + std::sin(orbit.azimuth) * left;
    const Vec3 eye =
        latest.position + distance * (std::cos(elevation) * back + std::sin(elevation) * up);
    const Vec3 target = latest.position + 0.15 * heading;
    const Vec3 forward = (target - eye).normalized();
    const Vec3 right = forward.cross(up).normalized();
    const View view{eye, forward, right, right.cross(forward)};
    Tile tile(mesh);

    // Keep a local metric grid fixed to the first pose, even as the view turns.
    const Vec3 from_start = latest.position - first.position;
    const double along = std::floor(from_start.dot(initial_heading));
    const double across = std::floor(from_start.dot(initial_left));
    const Vec3 center = first.position + along * initial_heading + across * initial_left +
        (from_start.dot(up) - 0.32) * up;
    for (int step = -13; step <= 13; ++step)
    {
        const Vec3 a = center + step * initial_heading;
        const Vec3 b = center + step * initial_left;
        const bool major = step % 5 == 0;
        view.Line(tile, a - 13 * initial_left, a + 13 * initial_left, major ? kMajorGrid : kGrid);
        view.Line(
            tile, b - 13 * initial_heading, b + 13 * initial_heading, major ? kMajorGrid : kGrid);
    }

    for (std::size_t i = 1; i < points.size(); ++i)
    {
        if (points[i].begins_segment)
            continue;
        const bool fresh = latest.timestamp_ns - points[i].timestamp_ns < 8'000'000'000;
        view.Line(tile, points[i - 1].position, points[i].position, fresh ? kRecent : kPast, true);
    }
    if (!points.empty())
    {
        view.Line(tile, points.back().position, latest.position, kRecent, true);
    }
    view.Line(tile, first.position - 0.08 * left, first.position + 0.08 * left, kOrigin, true);
    view.Line(
        tile, first.position - 0.08 * heading, first.position + 0.08 * heading, kOrigin, true);

    const Vec3& p = latest.position;
    const Vec3 rear_left = p - 0.34 * heading + 0.22 * left;
    const Vec3 rear_right = p - 0.34 * heading - 0.22 * left;
    const Vec3 front_left = p + 0.22 * heading + 0.22 * left;
    const Vec3 front_right = p + 0.22 * heading - 0.22 * left;
    view.Line(tile, rear_left, front_left, kBody, true);
    view.Line(tile, rear_right, front_right, kBody, true);
    view.Line(tile, rear_left, rear_right, kBody, true);
    view.Line(tile, front_left, front_right, kBody, true);
    view.Line(tile, p - 0.32 * up, p, kGlow, true);
    const Vec3 arrow = p + 0.82 * heading;
    view.Line(tile, p, arrow, kNose, true);
    view.Line(tile, arrow, p + 0.54 * heading + 0.18 * left, kNose, true);
    view.Line(tile, arrow, p + 0.54 * heading - 0.18 * left, kNose, true);
    constexpr double kDegrees = 180.0 / 3.14159265358979323846;
    return {static_cast<int>(std::lround(
                kDegrees * std::atan2(heading.dot(initial_left), heading.dot(initial_heading)))),
        stale};
}

}  // namespace rtsp_preview
