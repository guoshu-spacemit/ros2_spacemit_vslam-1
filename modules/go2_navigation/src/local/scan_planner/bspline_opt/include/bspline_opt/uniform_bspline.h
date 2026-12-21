/**
 * @file uniform_bspline.h
 * @brief Evaluate uniform B-splines and their kinematic limits.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Corrected the modification date.
 * Updated header guards and spline declarations.
 * Includes code from EGO-Planner (GPLv3).
 * Attribution and modification notice added on 2026-12-19.
 */
#ifndef UNIFORM_BSPLINE_H
#define UNIFORM_BSPLINE_H

#include <Eigen/Eigen>
#include <algorithm>
#include <iostream>
#include <vector>

namespace scan_planner
{
// An implementation of non-uniform B-spline with different dimensions
// It also represents uniform B-spline which is a special case of non-uniform
class UniformBspline
{
private:
    // Each column is one control point, with a row per coordinate.
    Eigen::MatrixXd control_points_;

    int p_, n_, m_;     // p degree, n+1 control points, m = n+p+1
    Eigen::VectorXd u_; // knots vector
    double interval_;   // knot span \delta t

    Eigen::MatrixXd GetDerivativeControlPoints();

    double limit_vel_, limit_acc_,
        feasibility_tolerance_; // physical limits and feasibility tolerance

public:
    UniformBspline() {}

    UniformBspline(const Eigen::MatrixXd& points, const int& order, const double& interval);
    ~UniformBspline();

    Eigen::MatrixXd GetControlPoints(void)
    {
        return control_points_;
    }

    // initialize as an uniform B-spline
    void SetUniformBspline(const Eigen::MatrixXd& points, const int& order, const double& interval);

    void SetKnot(const Eigen::VectorXd& knot);
    Eigen::VectorXd GetKnot();
    Eigen::MatrixXd GetControlPoint();
    double GetInterval();
    /// Write the first and last valid knot times. Return false for invalid bounds.
    bool GetTimeSpan(double& um, double& um_p);

    /// Evaluate at a knot parameter clamped to the valid spline domain.
    Eigen::VectorXd EvaluateDeBoor(const double& u) const;

    /// Evaluate elapsed seconds relative to the first valid knot.
    inline Eigen::VectorXd EvaluateDeBoorT(const double& t) const
    {
        return EvaluateDeBoor(t + u_(p_));
    }

    /// Return the first derivative spline using the same knot spacing.
    UniformBspline GetDerivative();

    // 3D B-spline interpolation of points in point_set, with boundary vel&acc
    // constraints
    // input : (K+2) points with boundary vel/acc; ts
    // output: (K+6) control_pts
    static void ParameterizeToBspline(const double& ts,
        const std::vector<Eigen::Vector3d>& point_set,
        const std::vector<Eigen::Vector3d>& start_end_derivative, Eigen::MatrixXd& ctrl_pts);

    /* check feasibility, adjust time */

    /// Set positive velocity and acceleration limits and a relative tolerance.
    void SetPhysicalLimits(const double& vel, const double& acc, const double& tolerance);
    /// Return true if limits hold and write the required time-scaling ratio.
    bool CheckFeasibility(double& ratio, bool show = false);
    void LengthenTime(const double& ratio);

    /* for performance evaluation */

    double GetTimeSum();
    double GetLength(const double& res = 0.01);
    double GetJerk();
    /// Write sampled mean and peak speed. Throws domain_error for an invalid interval.
    void GetMeanAndMaxVel(double& mean_v, double& max_v);
    /// Write mean and peak acceleration. Throws domain_error for an invalid interval.
    void GetMeanAndMaxAcc(double& mean_a, double& max_a);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace scan_planner
#endif // UNIFORM_BSPLINE_H
