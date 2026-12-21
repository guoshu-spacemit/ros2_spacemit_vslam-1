/**
 * @file test_velocity_minimum.cpp
 * @brief Exercise command floors and near-terminal stopping limits.
 */
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

#include "plan_manage/velocity_minimum.h"

namespace
{
constexpr double kLinearDeceleration = 0.60;
constexpr double kAngularDeceleration = 1.0;
constexpr double kMinimumVx = 0.30;
constexpr double kMinimumVy = 0.20;
constexpr double kMinimumYawRate = 0.10;
constexpr double kMaximumVx = 0.75;
constexpr double kMaximumVy = 0.35;
constexpr double kMaximumYawRate = 1.0;
constexpr double kLinearDeadband = 0.025;
constexpr double kAngularDeadband = 0.015;

void ExpectNear(double actual, double expected, const char* message)
{
    if (!(std::abs(actual - expected) < 1e-12))
    {
        std::cerr << message << ": expected " << expected << ", got " << actual << '\n';
        std::exit(EXIT_FAILURE);
    }
}
} // namespace

int main()
{
    using scan_planner::ApplyVelocityMinimum;
    using scan_planner::ComputeStoppingSpeedLimit;

    ExpectNear(ApplyVelocityMinimum(0.0, kMinimumVx, kMaximumVx, 0.0, kMaximumVx), 0.0,
        "true zero stays zero even with no deadband");
    ExpectNear(ApplyVelocityMinimum(-0.025, kMinimumVx, kMaximumVx, kLinearDeadband, kMaximumVx),
        0.0, "linear deadband boundary stays zero");
    ExpectNear(ApplyVelocityMinimum(
                    0.01, kMinimumYawRate, kMaximumYawRate, kAngularDeadband, kMaximumYawRate),
        0.0, "small yaw feedback is not promoted");

    ExpectNear(ApplyVelocityMinimum(0.08, kMinimumVx, kMaximumVx, kLinearDeadband, kMaximumVx),
        kMinimumVx, "forward command receives its minimum");
    ExpectNear(ApplyVelocityMinimum(-0.06, kMinimumVy, kMaximumVy, kLinearDeadband, kMaximumVy),
        -kMinimumVy, "lateral floor preserves negative sign");
    ExpectNear(ApplyVelocityMinimum(
                    -0.05, kMinimumYawRate, kMaximumYawRate, kAngularDeadband, kMaximumYawRate),
        -kMinimumYawRate, "yaw floor preserves negative sign");
    ExpectNear(ApplyVelocityMinimum(0.42, kMinimumVx, kMaximumVx, kLinearDeadband, kMaximumVx),
        0.42, "demand above the floor is retained");
    ExpectNear(ApplyVelocityMinimum(-1.0, kMinimumVx, kMaximumVx, kLinearDeadband, kMaximumVx),
        -kMaximumVx, "demand never exceeds its configured maximum");
    ExpectNear(ApplyVelocityMinimum(0.2, kMinimumVx, 0.2, kLinearDeadband, kMaximumVx), 0.0,
        "an infeasible minimum cannot override the configured maximum");

    const double near_room_limit = ComputeStoppingSpeedLimit(0.12, kLinearDeceleration);
    ExpectNear(near_room_limit, std::sqrt(0.144), "stopping speed from remaining linear room");
    ExpectNear(ApplyVelocityMinimum(0.60, kMinimumVx, kMaximumVx, kLinearDeadband, near_room_limit),
        near_room_limit, "terminal braking reduces demand above the feasible floor");
    ExpectNear(ApplyVelocityMinimum(0.45, kMinimumVx, kMaximumVx, kLinearDeadband, kMinimumVx),
        kMinimumVx, "the minimum remains valid at the stopping boundary");
    const double stop_room_limit = ComputeStoppingSpeedLimit(0.03, kLinearDeceleration);
    ExpectNear(ApplyVelocityMinimum(0.45, kMinimumVx, kMaximumVx, kLinearDeadband, stop_room_limit),
        0.0, "braking below the movement minimum goes straight to zero");
    ExpectNear(ApplyVelocityMinimum(0.08, kMinimumYawRate, kMaximumYawRate, kAngularDeadband,
                    ComputeStoppingSpeedLimit(0.002, kAngularDeceleration)),
        0.0, "near-target heading does not produce a minimum-rate oscillation");
    ExpectNear(ComputeStoppingSpeedLimit(-0.1, kLinearDeceleration), 0.0,
        "a command directed away from the terminal error has no stopping room");
    ExpectNear(ApplyVelocityMinimum(0.08, 0.0, kMaximumVx, kLinearDeadband, 0.04), 0.04,
        "disabling the floor keeps a continuous low-speed braking command");

    const auto nan = std::numeric_limits<double>::quiet_NaN();
    ExpectNear(ApplyVelocityMinimum(nan, kMinimumVx, kMaximumVx, kLinearDeadband, kMaximumVx), 0.0,
        "invalid input cannot produce movement");
    ExpectNear(ApplyVelocityMinimum(0.2, kMinimumVx, kMaximumVx, kLinearDeadband, nan), 0.0,
        "invalid stopping limit cannot produce movement");
    return EXIT_SUCCESS;
}
