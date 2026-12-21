/**
 * @file map_alignment.h
 * @brief Convert global navigation targets into the odometry frame.
 */
// SPDX-License-Identifier: Apache-2.0
#ifndef MAP_ALIGNMENT_H
#define MAP_ALIGNMENT_H

#include <cmath>
#include <string>

#include <Eigen/Geometry>

namespace scan_planner
{
// A value-type map-from-odom snapshot. Owners serialize access to their latest
// cache; copying this object pins the transform used for one planning attempt.
class MapAlignment
{
public:
    bool Update(const std::string& parent, const std::string& child,
        const std::string& expected_map, const std::string& expected_odom,
        const Eigen::Vector3d& translation, const Eigen::Quaterniond& rotation)
    {
        const double norm = rotation.norm();
        if (expected_map.empty() || expected_odom.empty() || expected_map == expected_odom ||
            parent != expected_map || child != expected_odom || !translation.allFinite() ||
            !rotation.coeffs().allFinite() || !std::isfinite(norm) || norm < 1e-9)
            return false;
        Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
        transform.linear() = rotation.normalized().toRotationMatrix();
        transform.translation() = translation;
        transform_ = transform;
        valid_ = true;
        return true;
    }

    bool IsValid() const
    {
        return valid_;
    }

    const Eigen::Isometry3d& Transform() const
    {
        return transform_;
    }

    Eigen::Vector3d PointToMap(const Eigen::Vector3d& point) const
    {
        return transform_ * point;
    }

    Eigen::Vector3d PointToOdom(const Eigen::Vector3d& point) const
    {
        return transform_.inverse() * point;
    }

    Eigen::Vector3d VectorToMap(const Eigen::Vector3d& vector) const
    {
        return transform_.linear() * vector;
    }

    Eigen::Vector3d VectorToOdom(const Eigen::Vector3d& vector) const
    {
        return transform_.linear().transpose() * vector;
    }

    Eigen::Quaterniond RotationToMap(const Eigen::Quaterniond& rotation) const
    {
        return Eigen::Quaterniond(transform_.linear()) * rotation;
    }

private:
    Eigen::Isometry3d transform_{Eigen::Isometry3d::Identity()};
    bool valid_{false};
};
} // namespace scan_planner
#endif // MAP_ALIGNMENT_H
