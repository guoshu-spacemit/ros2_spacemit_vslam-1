/**
 * @file body_plane_projection.h
 * @brief Project navigation targets into the robot's local ground plane.
 */
// SPDX-License-Identifier: Apache-2.0
#ifndef BODY_PLANE_PROJECTION_H
#define BODY_PLANE_PROJECTION_H

#include <cmath>
#include <optional>

#include <Eigen/Geometry>

namespace scan_planner
{
/** Project an odom point onto base_link Z=0 using one measured body pose. */
inline std::optional<Eigen::Affine3d> MakeBodyPlaneProjection(
    const Eigen::Vector3d& odom_body_position, const Eigen::Quaterniond& odom_body_orientation)
{
    const double norm = odom_body_orientation.norm();
    if (!odom_body_position.allFinite() || !std::isfinite(norm) || norm < 1e-9)
    {
        return std::nullopt;
    }

    Eigen::Isometry3d odom_from_body = Eigen::Isometry3d::Identity();
    odom_from_body.translation() = odom_body_position;
    odom_from_body.linear() = odom_body_orientation.normalized().toRotationMatrix();
    // Compose odom -> base_link -> zero base_link Z -> odom once per plan.
    return odom_from_body * Eigen::Scaling(1.0, 1.0, 0.0) * odom_from_body.inverse();
}
} // namespace scan_planner

#endif // BODY_PLANE_PROJECTION_H
