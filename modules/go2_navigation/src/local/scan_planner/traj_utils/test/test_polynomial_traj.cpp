/**
 * @file test_polynomial_traj.cpp
 * @brief Verify sampled speed for an empty, populated and reset trajectory.
 */
#include <traj_utils/polynomial_traj.h>

#include <cmath>
#include <cstdlib>

int main()
{
    PolynomialTraj trajectory;
    if (trajectory.GetLength() != 0.0 || trajectory.GetMeanVel() != 0.0)
        return EXIT_FAILURE;

    constexpr double kDurationSeconds = 0.05;
    trajectory.AddSegment({2.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}, kDurationSeconds);
    trajectory.Initialize();
    trajectory.GetTraj();
    const double length = trajectory.GetLength();
    const double mean_speed = trajectory.GetMeanVel();
    if (!(length > 0.0 && std::abs(mean_speed - length / kDurationSeconds) < 1e-9))
        return EXIT_FAILURE;

    trajectory.Reset();
    if (trajectory.GetLength() != 0.0 || trajectory.GetMeanVel() != 0.0)
        return EXIT_FAILURE;
    return EXIT_SUCCESS;
}
