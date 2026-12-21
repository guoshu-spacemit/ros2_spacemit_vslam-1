/**
 * @file reference_route.h
 * @brief Follow a global route and select reachable local targets.
 */
// SPDX-License-Identifier: Apache-2.0
#ifndef REFERENCE_ROUTE_H
#define REFERENCE_ROUTE_H

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Eigen>
#include <nav_msgs/msg/path.hpp>

namespace scan_planner
{
// A route is geometric data. Its progress follows measured position, independently
// of local trajectory time and independently of the selected lookahead point.
class ReferenceRoute
{
public:
    /// Recompute transition boundaries using the window and height change in metres.
    void ConfigureHeightTransitions(double window, double slope_change, double height_change)
    {
        height_window_ = window;
        height_slope_change_ = slope_change;
        height_change_threshold_ = height_change;
        RebuildHeightBoundaries();
    }

    /// Convert a ground path into a body path by adding body_height in metres.
    bool SetGroundPath(const nav_msgs::msg::Path& path, const std::string& frame,
        double body_height, std::string& error)
    {
        return SetPath(path, frame, body_height, false, error);
    }

    /// Replace the route after validation. On failure, return false and set error.
    bool SetPath(const nav_msgs::msg::Path& path, const std::string& frame, double body_height,
        bool input_is_body_height, std::string& error)
    {
        if (path.header.frame_id != frame)
        {
            error = "path frame must match grid_map.frame_id (" + frame + ")";
            return false;
        }
        std::vector<Eigen::Vector3d> points;
        for (const auto& pose : path.poses)
        {
            if (!pose.header.frame_id.empty() && pose.header.frame_id != frame)
            {
                error = "pose frame differs from the path frame";
                return false;
            }
            const auto& p = pose.pose.position;
            Eigen::Vector3d point(p.x, p.y, p.z + (input_is_body_height ? 0.0 : body_height));
            if (!point.allFinite())
            {
                error = "path contains a non-finite coordinate";
                return false;
            }
            if (points.empty() || (point - points.back()).norm() > 1e-6)
                points.push_back(point);
        }
        if (points.size() < 2)
        {
            error = "path requires at least two distinct points";
            return false;
        }
        std::vector<double> arc(points.size(), 0.0);
        for (size_t i = 1; i < points.size(); ++i)
        {
            arc[i] = arc[i - 1] + (points[i] - points[i - 1]).norm();
            if (!std::isfinite(arc[i]))
            {
                error = "path length is non-finite";
                return false;
            }
        }
        points_ = std::move(points);
        arc_ = std::move(arc);
        progress_ = 0.0;
        RebuildHeightBoundaries();
        return true;
    }

    void Clear()
    {
        points_.clear();
        arc_.clear();
        height_boundaries_.clear();
        progress_ = 0.0;
    }

    bool IsEmpty() const
    {
        return points_.empty();
    }

    double GetLength() const
    {
        return IsEmpty() ? 0.0 : arc_.back();
    }

    double GetProgress() const
    {
        return progress_;
    }

    const std::vector<Eigen::Vector3d>& GetPoints() const
    {
        return points_;
    }

    const std::vector<double>& HeightBoundaries() const
    {
        return height_boundaries_;
    }

    Eigen::Vector3d GetPosition(double s) const
    {
        s = std::clamp(s, 0.0, GetLength());
        const size_t i = GetSegment(s);
        const double ratio = (s - arc_[i]) / (arc_[i + 1] - arc_[i]);
        return points_[i] + ratio * (points_[i + 1] - points_[i]);
    }

    Eigen::Vector3d GetTangent(double s) const
    {
        const size_t i = GetSegment(std::clamp(s, 0.0, GetLength()));
        return (points_[i + 1] - points_[i]).normalized();
    }

    bool IsHeightBoundary(double s) const
    {
        const auto boundary =
            std::lower_bound(height_boundaries_.begin(), height_boundaries_.end(), s - 1e-6);
        return boundary != height_boundaries_.end() && std::abs(*boundary - s) <= 1e-6;
    }

    /// Project the measured position onto the route, advancing by at most max_advance.
    void UpdateProgress(const Eigen::Vector3d& position, double max_advance)
    {
        if (IsEmpty())
            return;
        const double upper = std::min(GetLength(), progress_ + max_advance);
        double nearest = std::numeric_limits<double>::infinity();
        double projected_s = progress_;
        for (size_t i = GetSegment(progress_); i + 1 < points_.size() && arc_[i] <= upper; ++i)
        {
            const Eigen::Vector3d delta = points_[i + 1] - points_[i];
            double s = arc_[i] + (position - points_[i]).dot(delta) / delta.norm();
            s = std::clamp(s, std::max(progress_, arc_[i]), std::min(upper, arc_[i + 1]));
            const Eigen::Vector3d projection = points_[i] + delta * ((s - arc_[i]) / delta.norm());
            const double distance = (position - projection).squaredNorm();
            // Keep the earlier segment on ties, especially at crossings.
            if (distance < nearest - 1e-9)
            {
                nearest = distance;
                projected_s = s;
            }
        }
        progress_ = projected_s;
    }

    // XY vertices remain seed references. Only a meaningful height transition
    // shortens the 3D arc window; continuous slopes do not create repeated goals.
    double GetLookahead(
        double distance, double boundary_skip, bool respect_height_transitions = true) const
    {
        const double end = std::min(GetLength(), progress_ + distance);
        if (!respect_height_transitions)
            return end;
        const auto boundary = std::upper_bound(
            height_boundaries_.begin(), height_boundaries_.end(), progress_ + boundary_skip);
        if (boundary != height_boundaries_.end() && *boundary <= end)
            return *boundary;
        return end;
    }

private:
    void RebuildHeightBoundaries()
    {
        height_boundaries_.clear();
        if (points_.size() < 3)
            return;
        // Compare average dz/ds on each side, rather than individual stair treads.
        // Requiring a flat side suppresses alternating averages within a flight.
        const double flat_slope = height_slope_change_ * 0.4;
        const double active_slope = height_slope_change_ * 0.9;
        int group_kind = 0;
        double group_peak = 0.0, group_score = 0.0, previous_candidate = 0.0;
        for (size_t i = 1; i + 1 < points_.size(); ++i)
        {
            const double s = arc_[i];
            const double before_s = std::max(0.0, s - height_window_);
            const double after_s = std::min(GetLength(), s + height_window_);
            const double z = points_[i].z();
            const double before_z = GetPosition(before_s).z(), after_z = GetPosition(after_s).z();
            const double before = (z - before_z) / (s - before_s);
            const double after = (after_z - z) / (after_s - s);
            const double change = std::abs(after - before);
            const double height_span =
                std::max({before_z, z, after_z}) - std::min({before_z, z, after_z});
            if (change + 1e-9 < height_slope_change_ ||
                height_span + 1e-9 < height_change_threshold_)
                continue;
            int kind = 0;
            if (std::abs(before) <= flat_slope && std::abs(after) >= active_slope)
                kind = 1; // entry, up or down
            else if (std::abs(after) <= flat_slope && std::abs(before) >= active_slope)
                kind = 2; // exit
            else if (before * after < 0.0 && std::abs(before) >= active_slope &&
                std::abs(after) >= active_slope)
                kind = before > 0.0 ? 3 : 4; // keep nearby peaks and troughs in separate groups
            if (kind == 0)
                continue;
            if (group_kind != 0 && (kind != group_kind || s - previous_candidate > height_window_))
            {
                height_boundaries_.push_back(group_peak);
                group_kind = 0;
            }
            if (group_kind == 0 || change > group_score)
            {
                group_peak = s;
                group_score = change;
            }
            group_kind = kind;
            previous_candidate = s;
        }
        if (group_kind != 0)
            height_boundaries_.push_back(group_peak);
    }

    size_t GetSegment(double s) const
    {
        const auto next = std::upper_bound(arc_.begin(), arc_.end(), s);
        return std::min(points_.size() - 2, static_cast<size_t>(next - arc_.begin() - 1));
    }

    std::vector<Eigen::Vector3d> points_;
    std::vector<double> arc_;
    std::vector<double> height_boundaries_;
    double progress_{0.0};
    double height_window_{0.5};
    double height_slope_change_{0.20};
    double height_change_threshold_{0.12};
};
} // namespace scan_planner
#endif // REFERENCE_ROUTE_H
