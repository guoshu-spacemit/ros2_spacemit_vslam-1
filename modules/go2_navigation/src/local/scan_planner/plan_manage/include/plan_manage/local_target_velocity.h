/**
 * @file local_target_velocity.h
 * @brief Determine the velocity for a local planning target.
 */
// SPDX-License-Identifier: Apache-2.0
#ifndef LOCAL_TARGET_VELOCITY_H
#define LOCAL_TARGET_VELOCITY_H

#include <Eigen/Eigen>

namespace scan_planner
{
// Preserve the ordinary local planner's stopping-distance policy. A rolling
// target is not the final goal: its remaining distance belongs to the full task.
inline Eigen::Vector3d LocalTargetVelocity(const Eigen::Vector3d& cruise_velocity,
    double remaining_distance, double max_velocity, double max_acceleration)
{
    const double stopping_distance = max_velocity * max_velocity / (2.0 * max_acceleration);
    return remaining_distance < stopping_distance ? Eigen::Vector3d::Zero() : cruise_velocity;
}
} // namespace scan_planner
#endif // LOCAL_TARGET_VELOCITY_H
