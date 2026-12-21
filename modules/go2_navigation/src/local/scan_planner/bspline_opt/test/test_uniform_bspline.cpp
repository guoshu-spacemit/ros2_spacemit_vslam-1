/**
 * @file test_uniform_bspline.cpp
 * @brief Check uniform spline interpolation and derivatives.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Corrected the modification date.
 * Extended coverage of spline derivatives and invalid intervals.
 */
#include <stdexcept>

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <bspline_opt/uniform_bspline.h>

TEST(UniformBspline, EvaluatesLinearControlPoints)
{
    Eigen::MatrixXd points = Eigen::MatrixXd::Zero(3, 6);
    for (int i = 0; i < points.cols(); ++i)
        points(0, i) = static_cast<double>(i);

    scan_planner::UniformBspline spline(points, 3, 1.0);
    EXPECT_NEAR(spline.EvaluateDeBoorT(0.0).x(), 1.0, 1e-9);
    EXPECT_NEAR(spline.EvaluateDeBoorT(2.0).x(), 3.0, 1e-9);
    EXPECT_NEAR(spline.EvaluateDeBoorT(2.0).y(), 0.0, 1e-9);
}

TEST(UniformBspline, DerivativeMatchesLinearSlope)
{
    Eigen::MatrixXd points = Eigen::MatrixXd::Zero(3, 6);
    for (int i = 0; i < points.cols(); ++i)
        points(0, i) = static_cast<double>(i);

    auto derivative = scan_planner::UniformBspline(points, 3, 0.5).GetDerivative();
    const Eigen::Vector3d velocity = derivative.EvaluateDeBoorT(0.75);
    EXPECT_NEAR(velocity.x(), 2.0, 1e-9);
    EXPECT_NEAR(velocity.y(), 0.0, 1e-9);
    EXPECT_NEAR(velocity.z(), 0.0, 1e-9);
}

TEST(UniformBspline, RejectsMissingDerivativeInterval)
{
    const Eigen::MatrixXd points = Eigen::MatrixXd::Zero(3, 2);
    scan_planner::UniformBspline spline(points, 3, 1.0);
    double start = 0.0;
    double end = 0.0;
    EXPECT_FALSE(spline.GetTimeSpan(start, end));
    EXPECT_THROW(spline.GetMeanAndMaxVel(start, end), std::domain_error);
    EXPECT_THROW(spline.GetMeanAndMaxAcc(start, end), std::domain_error);
}
