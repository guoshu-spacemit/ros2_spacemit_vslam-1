/**
 * @file gradient_descent_optimizer.h
 * @brief Refine the local B-spline using gradient descent.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Corrected the modification date.
 * Updated header guards and formatting.
 * Includes code from EGO-Planner (GPLv3).
 * Attribution and modification notice added on 2026-12-19.
 */
#ifndef GRADIENT_DESCENT_OPTIMIZER_H
#define GRADIENT_DESCENT_OPTIMIZER_H

#include <iostream>
#include <limits>
#include <vector>
#include <Eigen/Eigen>

class GradientDescentOptimizer
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /// Return the objective at x, write its gradient and request early exit if needed.
    typedef double (*ObjectiveFunction)(
        const Eigen::VectorXd& x, Eigen::VectorXd& grad, bool& force_return, void* data);

    enum OptimizationResult
    {
        FIND_MIN,
        FAILED,
        RETURN_BY_ORDER,
        REACH_MAX_ITERATION
    };

    GradientDescentOptimizer(int v_num, ObjectiveFunction objf, void* f_data)
    {
        variable_num_ = v_num;
        objfun_ = objf;
        f_data_ = f_data;
    };

    void SetMaxIterations(int limit)
    {
        iter_limit_ = limit;
    }

    void SetMaxEvaluations(int limit)
    {
        invoke_limit_ = limit;
    }

    void SetRelativeTolerance(double xtol_rel)
    {
        xtol_rel_ = xtol_rel;
    }

    void SetAbsoluteTolerance(double xtol_abs)
    {
        xtol_abs_ = xtol_abs;
    }

    void SetMinimumGradient(double min_grad)
    {
        min_grad_ = min_grad;
    }

    /// Update the initial vector in place and store the best objective in opt_f.
    OptimizationResult Optimize(Eigen::VectorXd& x_init_optimal, double& opt_f);

private:
    int variable_num_{0};
    int iter_limit_{std::numeric_limits<int>::max()};
    int invoke_limit_{std::numeric_limits<int>::max()};
    double xtol_rel_;
    double xtol_abs_;
    double min_grad_;
    double time_limit_;
    void* f_data_;
    ObjectiveFunction objfun_;
};

#endif // GRADIENT_DESCENT_OPTIMIZER_H
