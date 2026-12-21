/**
 * @file test_map_alignment.cpp
 * @brief Check map alignment and body-plane target projection.
 */
#include <plan_manage/body_plane_projection.h>
#include <plan_manage/map_alignment.h>
#include <plan_manage/reference_route.h>

#include <cstdlib>
#include <iostream>
#include <limits>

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

void TestBodyPlaneProjection()
{
    const Eigen::Vector3d body_origin(1.2, -2.3, 1.0);
    const Eigen::Quaterniond yaw(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()));
    const Eigen::Quaterniond orientation = yaw * Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(-0.18, Eigen::Vector3d::UnitX());
    Eigen::Quaterniond scaled_orientation = orientation;
    scaled_orientation.coeffs() *= 2.0;
    const auto projection = scan_planner::MakeBodyPlaneProjection(body_origin, scaled_orientation);
    Require(projection.has_value(), "valid translated, tilted body pose rejected");
    const Eigen::Vector3d body_target(1.7, -0.6, 0.0);

    for (const double candidate_z : {-0.4, 0.0, 0.7})
    {
        const Eigen::Vector3d body_candidate(body_target.x(), body_target.y(), candidate_z);
        const Eigen::Vector3d odom_candidate = body_origin + orientation * body_candidate;
        const Eigen::Vector3d odom_target = *projection * odom_candidate;
        const Eigen::Vector3d recovered = orientation.conjugate() * (odom_target - body_origin);
        Require((recovered - body_target).norm() < 1e-12,
            "rolling target projection did not preserve body XY and set body Z to zero");
        Require(std::abs(odom_target.z() - body_origin.z()) > 0.05,
            "rolling target was flattened in odom even though the body plane is tilted");
    }

    const auto level_projection = scan_planner::MakeBodyPlaneProjection(body_origin, yaw);
    Require(level_projection &&
            ((*level_projection * Eigen::Vector3d(3.0, 4.0, 2.0)) -
                Eigen::Vector3d(3.0, 4.0, body_origin.z()))
                    .norm() < 1e-12,
        "level body with odom yaw changed the candidate XY or ignored body height");

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double infinity = std::numeric_limits<double>::infinity();
    Require(!scan_planner::MakeBodyPlaneProjection(Eigen::Vector3d(0, 0, nan), yaw) &&
            !scan_planner::MakeBodyPlaneProjection(body_origin, Eigen::Quaterniond(0, 0, 0, 0)) &&
            !scan_planner::MakeBodyPlaneProjection(body_origin, Eigen::Quaterniond(nan, 0, 0, 0)) &&
            !scan_planner::MakeBodyPlaneProjection(
                body_origin, Eigen::Quaterniond(infinity, 0, 0, 0)),
        "invalid odom body pose produced a projection");
}
} // namespace

int main()
{
    TestBodyPlaneProjection();
    scan_planner::MapAlignment alignment;
    Require(!alignment.IsValid(), "an absent transform was accepted as map alignment");
    const Eigen::Quaterniond rotation = Eigen::AngleAxisd(0.6, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(-0.3, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX());
    const Eigen::Vector3d translation(4.0, -2.0, 0.7);
    Require(alignment.Update("map", "odom", "map", "odom", translation, rotation),
        "valid nontrivial rigid transform rejected");
    const Eigen::Vector3d local(1.0, 2.0, 0.4);
    const Eigen::Vector3d mapped = rotation * local + translation;
    Require((alignment.PointToMap(local) - mapped).norm() < 1e-12 &&
            (alignment.PointToOdom(mapped) - local).norm() < 1e-12,
        "points were renamed or transformed in the wrong direction");
    const Eigen::Vector3d velocity(0.75, -0.2, 0.1);
    Require((alignment.VectorToMap(velocity) - rotation * velocity).norm() < 1e-12 &&
            (alignment.VectorToOdom(alignment.VectorToMap(velocity)) - velocity).norm() < 1e-12,
        "a translation was applied to a velocity vector");
    const Eigen::Quaterniond body(Eigen::AngleAxisd(-0.4, Eigen::Vector3d::UnitX()));
    Require(alignment.RotationToMap(body).angularDistance(rotation * body) < 1e-12,
        "non-planar body rotation composition is incorrect");

    const auto pinned = alignment;
    const auto unchanged = alignment.Transform().matrix();
    const Eigen::Vector3d invalid(std::numeric_limits<double>::quiet_NaN(), 0, 0);
    Require(!alignment.Update("wrong", "odom", "map", "odom", translation, rotation) &&
            !alignment.Update("map", "wrong", "map", "odom", translation, rotation) &&
            !alignment.Update("map", "odom", "map", "odom", invalid, rotation) &&
            !alignment.Update(
                "map", "odom", "map", "odom", translation, Eigen::Quaterniond(0, 0, 0, 0)) &&
            (alignment.Transform().matrix() - unchanged).norm() == 0.0 && alignment.IsValid(),
        "invalid metadata replaced the last valid transform");
    Require(alignment.Update(
                "map", "odom", "map", "odom", translation + Eigen::Vector3d(0.5, 0, 0), rotation),
        "a later valid localization correction was rejected");
    Require((pinned.Transform().matrix() - unchanged).norm() == 0.0 &&
            (alignment.PointToMap(local) - pinned.PointToMap(local) - Eigen::Vector3d(0.5, 0, 0))
                    .norm() < 1e-12,
        "a cache update changed an existing planning snapshot");

    // The route remains fixed in map. A normal planning pass uses the corrected
    // map body to select its goal, then transforms just that goal back to odom.
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    for (double x : {0.0, 3.0, 8.0})
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = x;
        pose.pose.position.z = 0.4;
        path.poses.push_back(pose);
    }
    scan_planner::ReferenceRoute route;
    std::string error;
    Require(route.SetPath(path, "map", 0.4, true, error), "fixed map route rejected");
    scan_planner::MapAlignment first, corrected;
    Require(first.Update("map", "odom", "map", "odom", Eigen::Vector3d::Zero(),
                Eigen::Quaterniond::Identity()) &&
            corrected.Update("map", "odom", "map", "odom", Eigen::Vector3d(0.5, 0, 0),
                Eigen::Quaterniond::Identity()),
        "translation correction setup failed");
    const Eigen::Vector3d body_odom(1, 0, 0.4);
    route.UpdateProgress(first.PointToMap(body_odom), 1.5);
    const auto original_goal_map = route.GetPosition(route.GetLookahead(3.0, 0.15, false));
    const auto original_route = route.GetPoints();
    route.UpdateProgress(corrected.PointToMap(body_odom), 1.5);
    const auto corrected_goal_map = route.GetPosition(route.GetLookahead(3.0, 0.15, false));
    Require(std::abs(route.GetProgress() - 1.5) < 1e-12 &&
            (corrected_goal_map - original_goal_map - Eigen::Vector3d(0.5, 0, 0)).norm() < 1e-12 &&
            (corrected.PointToOdom(corrected_goal_map) - Eigen::Vector3d(4, 0, 0.4)).norm() < 1e-12,
        "normal planning did not use corrected map progress and an inverse-transformed local goal");
    Require(route.GetPoints().size() == original_route.size() &&
            (route.GetPoints().back() - original_route.back()).norm() == 0.0,
        "using a localization correction rewrote the fixed map route");
    const Eigen::Vector3d fixed_fallback_map(5, 0, 0.4);
    Require((corrected.PointToOdom(fixed_fallback_map) - first.PointToOdom(fixed_fallback_map) -
                Eigen::Vector3d(-0.5, 0, 0))
                .norm() < 1e-12,
        "a fixed fallback goal was frozen in the old odom coordinates");
    std::cout << "Map reference alignment checks passed\n";
    return 0;
}
