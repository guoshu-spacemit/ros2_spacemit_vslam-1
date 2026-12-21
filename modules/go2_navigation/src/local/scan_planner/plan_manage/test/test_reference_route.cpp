/**
 * @file test_reference_route.cpp
 * @brief Check route following and local target selection.
 */
#include <plan_manage/reference_route.h>
#include <plan_manage/local_target_velocity.h>

#include <cstdlib>
#include <iostream>

namespace
{
void Require(bool condition, const char* message)
{
    if (!condition)
    {
        std::cerr << message << '\n';
        std::exit(1);
    }
}

nav_msgs::msg::Path MakePath(const std::vector<Eigen::Vector3d>& points)
{
    nav_msgs::msg::Path result;
    result.header.frame_id = "world";
    for (const auto& point : points)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = point.x();
        pose.pose.position.y = point.y();
        pose.pose.position.z = point.z();
        result.poses.push_back(pose);
    }
    return result;
}
} // namespace

int main()
{
    scan_planner::ReferenceRoute route;
    std::string error;
    auto ground_path = MakePath({{0, 0, 0}, {0, 0, 0}, {5, 0, 1}, {5, 5, 2}});
    Require(route.SetGroundPath(ground_path, "world", 0.4, error), "valid ground path rejected");
    Require(route.GetPoints().size() == 3, "adjacent duplicate not removed");
    Require(std::abs(route.GetPoints().front().z() - 0.4) < 1e-9, "body-height offset missing");
    Require(std::abs(route.GetPoints().back().z() - 2.4) < 1e-9, "floor-height change lost");
    Require(std::abs(route.GetLookahead(10, 0.3) - 10.0) < 1e-9,
        "ordinary XY corner truncated the 3D arc window");
    const double old_length = route.GetLength();
    ground_path.header.frame_id = "map";
    Require(!route.SetGroundPath(ground_path, "world", 0.4, error), "wrong path frame accepted");
    Require(route.GetLength() == old_length, "rejected input modified the existing route");
    ground_path.header.frame_id = "world";
    ground_path.poses.front().header.frame_id = "map";
    Require(!route.SetGroundPath(ground_path, "world", 0.4, error), "mixed pose frames accepted");
    ground_path.poses.front().header.frame_id.clear();
    ground_path.poses.back().pose.position.z = std::numeric_limits<double>::quiet_NaN();
    Require(!route.SetGroundPath(ground_path, "world", 0.4, error), "non-finite path accepted");
    Require(!route.SetGroundPath(MakePath({{0, 0, 0}, {0, 0, 0}}), "world", 0.4, error),
        "collapsed route accepted");

    Require(route.SetGroundPath(MakePath({{0, 0, 0}, {5, 0, 0}, {5, 5, 0}, {0, 5, 0}, {0, 0, 0}}),
                "world", 0.4, error),
        "loop rejected");
    route.UpdateProgress({0, 0, 0.4}, 1.5);
    Require(route.GetProgress() == 0.0, "self-crossing jumped to the end");
    route.UpdateProgress({1, 0, 0.4}, 1.5);
    Require(std::abs(route.GetProgress() - 1.0) < 1e-9, "measured progress incorrect");
    route.UpdateProgress({0.5, 0, 0.4}, 1.5);
    Require(route.GetProgress() == 1.0, "route progress moved backwards");
    const double target = route.GetLookahead(10, 0.3);
    Require(
        target == 11.0, "loop lookahead used straight-line distance or stopped at an XY corner");
    Require(route.GetProgress() == 1.0, "selecting target advanced measured progress");

    Require(route.SetGroundPath(MakePath({{0, 0, 0}, {1, 0, 1}, {1, 1, 2}}), "world", 0.4, error),
        "sloped route rejected");
    Require((route.GetPosition(std::sqrt(2.0)) - Eigen::Vector3d(1, 0, 1.4)).norm() < 1e-9,
        "interpolated route goal lost its physical height");

    Require(route.SetGroundPath(MakePath({{0, 0, 0}, {1, 0, 0}}), "world", 0.4, error),
        "terminal correction route rejected");
    const Eigen::Vector3d displaced_end(1.2, 0.3, 0.4);
    route.UpdateProgress(displaced_end, 2.0);
    Require(route.GetProgress() == route.GetLength(),
        "terminal projection did not reach the route end");
    const auto correction_goal = route.GetPosition(route.GetLookahead(3.0, 0.15, false));
    Require((correction_goal - route.GetPoints().back()).norm() < 1e-9 &&
            (correction_goal - displaced_end).norm() > 0.15,
        "zero remaining arc erased the measured lateral correction goal");

    Require(route.SetGroundPath(MakePath({{0, 0, 0}, {0.18, 0, 0}}), "world", 0.4, error),
        "route shorter than 0.2 m rejected");
    const double short_target = route.GetLookahead(1.5, 0.15);
    Require(short_target == 0.18 &&
            (route.GetPosition(short_target) - Eigen::Vector3d(0.18, 0, 0.4)).norm() < 1e-9,
        "short final route lost its valid endpoint");

    std::vector<Eigen::Vector3d> zigzag{{0, 0, 0}};
    for (int i = 1; i <= 50; ++i)
        zigzag.emplace_back(i * 0.1, (i % 2) * 0.05, 0.0);
    Require(route.SetGroundPath(MakePath(zigzag), "world", 0.4, error), "grid zigzag rejected");
    Require(
        route.HeightBoundaries().empty() && std::abs(route.GetLookahead(3.0, 0.15) - 3.0) < 1e-9,
        "grid zigzag accumulated turns and shortened the normal window");

    // A whole continuous ramp is one height-changing flight, even when a 3 m
    // window gains more than one metre of height. Only entry and exit are goals.
    std::vector<Eigen::Vector3d> ramp{{0, 0, 0}, {1, 0, 0}};
    for (int i = 1; i <= 60; ++i)
        ramp.emplace_back(1.0 + i * 0.1, 0, i * 0.04);
    ramp.emplace_back(8, 0, 2.4);
    Require(route.SetGroundPath(MakePath(ramp), "world", 0.4, error), "dense ramp rejected");
    Require(route.HeightBoundaries().size() == 2 &&
            std::abs(route.HeightBoundaries().front() - 1.0) < 1e-8 &&
            std::abs(route.HeightBoundaries().back() - (1.0 + 6.0 * std::sqrt(1.16))) < 1e-8,
        "continuous ramp created goals within its slope or lost entry/exit");
    Require(route.GetLookahead(3.0, 0.15) == route.HeightBoundaries().front(),
        "ramp entry was not selected as a height target");
    route.UpdateProgress(route.GetPosition(2.0), 2.1);
    const double ramp_window_end = route.GetLookahead(3.0, 0.15);
    Require(std::abs(ramp_window_end - route.GetProgress() - 3.0) < 1e-8 &&
            route.GetPosition(ramp_window_end).z() - route.GetPosition(route.GetProgress()).z() >
                1.0,
        "continuous ramp was truncated by accumulated height gain");
    for (auto& point : ramp)
        point.z() = 2.4 - point.z();
    Require(route.SetGroundPath(MakePath(ramp), "world", 0.4, error) &&
            route.HeightBoundaries().size() == 2,
        "descending ramp lost its entry or exit");

    // Averaged slopes must reject individual treads inside an ascending or
    // descending staircase, while retaining both flight boundaries.
    for (double direction : {1.0, -1.0})
    {
        std::vector<Eigen::Vector3d> stairs{{0, 0, 0}, {1, 0, 0}};
        double x = 1.0, z = 0.0;
        for (int i = 0; i < 15; ++i)
        {
            x += 0.1;
            z += direction * 0.15;
            stairs.emplace_back(x, 0, z);
            x += 0.2;
            stairs.emplace_back(x, 0, z);
        }
        stairs.emplace_back(x + 1.0, 0, z);
        Require(route.SetGroundPath(MakePath(stairs), "world", 0.4, error) &&
                route.HeightBoundaries().size() == 2,
            "stair treads generated repeated height targets inside a flight");
    }

    // A real .148 m first riser must not be rejected by a .15 m height cutoff.
    // Independent steps and short rise/fall bumps are tested in both directions.
    for (double height : {0.148, 0.15, 0.20})
        for (double direction : {1.0, -1.0})
        {
            const double z = height * direction;
            Require(
                route.SetGroundPath(MakePath({{0, 0, 0}, {1, 0, 0}, {1.05, 0, z}, {2.05, 0, z}}),
                    "world", 0.4, error) &&
                    route.HeightBoundaries().size() == 2,
                "short independent step lost its entry or exit");
            const double entry = route.HeightBoundaries().front();
            Require(route.GetLookahead(3.0, 0.15) == entry && route.IsHeightBoundary(entry),
                "independent step entry did not limit the window");
            route.UpdateProgress(route.GetPosition(entry - 0.1), 1.5);
            Require(route.GetLookahead(3.0, 0.15) > entry,
                "height boundary near measured progress repeatedly pinned the target");
            Require(route.SetGroundPath(
                        MakePath({{0, 0, 0}, {1, 0, 0}, {1.1, 0, z}, {1.2, 0, 0}, {2.2, 0, 0}}),
                        "world", 0.4, error) &&
                    !route.HeightBoundaries().empty(),
                "short rise/fall cancelled within the averaged height window");
            const double peak = route.HeightBoundaries().front();
            Require(std::abs(route.GetPosition(peak).z() - (z + 0.4)) < 1e-8,
                "short rise/fall boundary lost its actual peak or trough height");
        }

    Require(route.SetGroundPath(MakePath({{0, 0, 0}, {1, 0, 0}, {1.1, 0, 0.148}, {1.2, 0, 0},
                                    {1.3, 0, -0.148}, {1.4, 0, 0}, {2.4, 0, 0}}),
                "world", 0.4, error),
        "nearby height peak and trough route rejected");
    const double short_rise_arc = std::hypot(0.1, 0.148);
    Require(2.0 * short_rise_arc < 0.5 && route.IsHeightBoundary(1.0 + short_rise_arc) &&
            route.IsHeightBoundary(1.0 + 3.0 * short_rise_arc),
        "nearby opposite height extrema were merged into one boundary");

    // The two rooms overlap in XY. A real body must leave through the lower
    // north door, follow the outer ramp, and return through the upper door.
    Require(route.SetGroundPath(
                MakePath({{0, 0, 0}, {-3, 3, 0}, {-3, 4.5, 0}, {-1.5, 4.5, 0.6}, {0, 4.5, 1.2},
                    {1.5, 4.5, 1.8}, {3, 4.5, 2.4}, {3, 3, 2.4}, {0, 0, 2.4}}),
                "world", 0.4, error),
        "stacked-floor route rejected");
    const Eigen::Vector3d lower_body(0, 0, 0.4);
    const Eigen::Vector3d upper_body(0, 0, 2.8);
    Require(
        (route.GetPoints().front().head<2>() - route.GetPoints().back().head<2>()).norm() == 0.0 &&
            (route.GetPoints().back() - lower_body).norm() > 2.3,
        "overlapping floor endpoints lost their physical height separation");
    for (int i = 0; i < 100; ++i)
        route.UpdateProgress(lower_body, 1.0);
    Require(route.GetProgress() == 0.0 && route.GetLength() - route.GetProgress() > 0.15,
        "stationary lower-floor body jumped toward the same-XY upper goal");
    bool sampled_ramp = false;
    for (double s = 0.05; s < route.GetLength(); s += 0.05)
    {
        const Eigen::Vector3d measured_body = route.GetPosition(s);
        route.UpdateProgress(measured_body, 1.0);
        Require(std::abs(route.GetProgress() - s) < 1e-8,
            "measured 3D ramp motion jumped ahead or lost route progress");
        if (s < route.GetLength() - 0.2)
            Require(route.GetLength() - route.GetProgress() > 0.15,
                "stacked-floor route exhausted before measured body returned upstairs");
        if (measured_body.z() > 0.5 && measured_body.z() < 2.6)
        {
            const double ramp_target = route.GetLookahead(1.0, 0.15);
            Require(route.GetPosition(ramp_target).allFinite() &&
                    route.GetPosition(ramp_target).z() > measured_body.z(),
                "rolling ramp goal lost its height above the measured body");
            sampled_ramp = true;
        }
    }
    Require(sampled_ramp, "stacked-floor regression did not execute the ramp");
    route.UpdateProgress(upper_body, 1.0);
    Require(route.GetLength() - route.GetProgress() < 1e-8 &&
            (route.GetPoints().back() - upper_body).norm() < 1e-8,
        "upper-floor physical arrival did not complete the 3D route");
    Require((route.GetPoints().back() - lower_body).norm() > 0.15,
        "route-end progress incorrectly makes a lower-floor same-XY pose an arrival");
    route.Clear();
    Require(route.IsEmpty() && route.GetLength() == 0.0 && route.GetProgress() == 0.0 &&
            route.HeightBoundaries().empty(),
        "cancel did not clear route");

    // External body-height paths share the exact XYZ used for execution and
    // display. Their rolling target uses the configured arc lookahead even
    // across a ramp entry, instead of applying a second body-height offset.
    const auto body_path = MakePath({{0, 0, 0.4}, {1, 0, 0.4}, {4, 0, 1.6}, {5, 0, 1.6}});
    Require(route.SetPath(body_path, "world", 0.4, true, error), "body-height path rejected");
    Require((route.GetPoints().front() - Eigen::Vector3d(0, 0, 0.4)).norm() < 1e-9 &&
            (route.GetPoints().back() - Eigen::Vector3d(5, 0, 1.6)).norm() < 1e-9,
        "body-height path received a duplicate height offset");
    Require(route.HeightBoundaries().size() == 2 && route.GetLookahead(3.0, 0.15) == 1.0,
        "legacy ground-path height-boundary policy changed");
    const double body_target_s = route.GetLookahead(3.0, 0.15, false);
    const double ramp_distance = 2.0 / std::sqrt(1.16);
    const Eigen::Vector3d body_target(1.0 + ramp_distance, 0, 0.4 + 0.4 * ramp_distance);
    Require(body_target_s == 3.0 && (route.GetPosition(body_target_s) - body_target).norm() < 1e-9,
        "body target lost its configured lookahead or its path XYZ");
    Require(route.GetLookahead(1.5, 0.15, false) == 1.5,
        "body-path lookahead ignored a nondefault forward range");
    route.UpdateProgress(route.GetPosition(route.GetLength() - 0.2), route.GetLength());
    Require(route.GetLookahead(3.0, 0.15, false) == route.GetLength() &&
            (route.GetPosition(route.GetLookahead(3.0, 0.15, false)) - Eigen::Vector3d(5, 0, 1.6))
                    .norm() < 1e-9,
        "body lookahead extended beyond the global endpoint");
    Require(route.SetPath(body_path, "world", 0.4, false, error) &&
            std::abs(route.GetPoints().front().z() - 0.8) < 1e-9,
        "default ground-path height conversion changed");
    // The route supplies one rolling goal even when its interior bends or
    // changes height. It does not require a local spline to fit those vertices.
    const auto bent_body_path = MakePath({{0, 0, 0.4}, {1, 0, 0.4}, {1, 1, 0.7}, {4, 1, 0.7}});
    Require(route.SetPath(bent_body_path, "world", 0.4, true, error), "bent body path rejected");
    const double selected_s = route.GetLookahead(3.0, 0.15, false);
    Require(selected_s == 3.0 && route.GetProgress() == 0.0,
        "selecting a rolling goal stopped at an interior bend or advanced progress");
    const Eigen::Vector3d selected_goal = route.GetPosition(selected_s);
    const Eigen::Vector3d cruise = (selected_goal - route.GetPoints().front()).normalized() * 0.75;
    const Eigen::Vector3d intermediate_velocity =
        scan_planner::LocalTargetVelocity(cruise, route.GetLength() - selected_s, 0.75, 0.5);
    Require((intermediate_velocity - cruise).norm() < 1e-9 &&
            std::abs(intermediate_velocity.norm() - 0.75) < 1e-9,
        "intermediate goal added a route-specific speed reduction");
    // A locally adjusted goal remains an intermediate goal. Moving it closer
    // must not make its local window act as the end of the navigation task.
    Require((scan_planner::LocalTargetVelocity(cruise, 2.0, 0.75, 0.5) - cruise).norm() < 1e-9,
        "shortened local window forced an intermediate stop");
    route.UpdateProgress(route.GetPosition(route.GetLength() - 0.3), route.GetLength());
    const double final_s = route.GetLookahead(3.0, 0.15, false);
    Require(final_s == route.GetLength() &&
            scan_planner::LocalTargetVelocity(cruise, route.GetLength() - final_s, 0.75, 0.5)
                .isZero(1e-12),
        "final endpoint did not use the ordinary local stopping policy");
    const double stopping_distance = 0.75 * 0.75 / (2.0 * 0.5);
    Require(scan_planner::LocalTargetVelocity(cruise, stopping_distance - 1e-6, 0.75, 0.5)
                .isZero(1e-12) &&
            (scan_planner::LocalTargetVelocity(cruise, stopping_distance + 1e-6, 0.75, 0.5) -
                cruise)
                    .norm() < 1e-9,
        "shared local braking distance changed");
    const Eigen::Vector3d configured_cruise(0.4, 0, 0);
    Require(
        (scan_planner::LocalTargetVelocity(configured_cruise, 1.0, 0.4, 0.2) - configured_cruise)
                    .norm() < 1e-9 &&
            scan_planner::LocalTargetVelocity(configured_cruise, 0.18, 0.4, 0.2).isZero(1e-12),
        "local goal policy ignored configured velocity or acceleration");
    std::cout << "Reference route checks passed\n";
    return 0;
}
