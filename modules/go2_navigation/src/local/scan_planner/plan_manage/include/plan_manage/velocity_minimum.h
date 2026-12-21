/**
 * @file velocity_minimum.h
 * @brief Apply minimum command speeds within stopping and velocity limits.
 */
#ifndef VELOCITY_MINIMUM_H
#define VELOCITY_MINIMUM_H

#include <algorithm>
#include <cmath>

namespace scan_planner
{
// Return the speed that can stop in the remaining distance or angle along the command.
inline double ComputeStoppingSpeedLimit(double remaining_room, double deceleration)
{
    if (!std::isfinite(remaining_room) || !std::isfinite(deceleration) || remaining_room <= 0.0 ||
        deceleration <= 0.0)
    {
        return 0.0;
    }
    return std::sqrt(2.0 * deceleration * remaining_room);
}

// Floor meaningful signed demand only where the speed limit permits useful motion.
// Use the configured maximum as stopping_limit when no terminal braking applies.
inline double ApplyVelocityMinimum(
    double demand, double minimum, double maximum, double deadband, double stopping_limit)
{
    if (!std::isfinite(demand) || !std::isfinite(minimum) || !std::isfinite(maximum) ||
        !std::isfinite(deadband) || minimum < 0.0 || deadband < 0.0 || !(stopping_limit >= 0.0))
    {
        return 0.0;
    }
    const double allowed_speed = std::min(maximum, stopping_limit);
    if (std::abs(demand) <= deadband || allowed_speed <= 0.0 || allowed_speed < minimum)
    {
        return 0.0;
    }
    return std::copysign(std::clamp(std::abs(demand), minimum, allowed_speed), demand);
}
} // namespace scan_planner

#endif // VELOCITY_MINIMUM_H
