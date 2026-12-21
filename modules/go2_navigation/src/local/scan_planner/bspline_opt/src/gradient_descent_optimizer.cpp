/**
 * @file gradient_descent_optimizer.cpp
 * @brief Refine the local B-spline using gradient descent.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Corrected the modification date.
 * Reformatted the optimizer and added file documentation.
 * Includes code from EGO-Planner (GPLv3).
 * Attribution and modification notice added on 2026-12-19.
 */
#include <bspline_opt/gradient_descent_optimizer.h>

#include <cmath>

#define RESET "\033[0m"
#define RED "\033[31m"

GradientDescentOptimizer::OptimizationResult GradientDescentOptimizer::Optimize(
    Eigen::VectorXd& x_init_optimal, double& opt_f)
{
    if (min_grad_ < 1e-10)
    {
        std::cout << RED << "min_grad_ is invalid:" << min_grad_ << RESET << std::endl;
        return FAILED;
    }
    if (iter_limit_ <= 2)
    {
        std::cout << RED << "iter_limit_ is invalid:" << iter_limit_ << RESET << std::endl;
        return FAILED;
    }

    void* f_data = f_data_;
    int iter = 2;
    int invoke_count = 2;
    bool force_return;
    Eigen::VectorXd x_k(x_init_optimal), x_kp1(x_init_optimal.rows());
    double cost_k, cost_kp1, cost_min;
    Eigen::VectorXd grad_k(x_init_optimal.rows()), grad_kp1(x_init_optimal.rows());

    cost_k = objfun_(x_k, grad_k, force_return, f_data);
    if (force_return)
        return RETURN_BY_ORDER;
    cost_min = cost_k;
    double max_grad = std::max(std::abs(grad_k.maxCoeff()), std::abs(grad_k.minCoeff()));
    constexpr double kMaxInitialMovement = 0.1; // meter
    double alpha0 = max_grad < kMaxInitialMovement ? 1.0 : (kMaxInitialMovement / max_grad);
    x_kp1 = x_k - alpha0 * grad_k;
    cost_kp1 = objfun_(x_kp1, grad_kp1, force_return, f_data);
    if (force_return)
        return RETURN_BY_ORDER;
    if (cost_min > cost_kp1)
        cost_min = cost_kp1;

    /*** start iteration ***/
    while (++iter <= iter_limit_ && invoke_count <= invoke_limit_)
    {
        Eigen::VectorXd s = x_kp1 - x_k;
        Eigen::VectorXd y = grad_kp1 - grad_k;
        double alpha = s.dot(y) / y.dot(y);
        if (std::isnan(alpha) || std::isinf(alpha))
        {
            std::cout << RED << "step size invalid! alpha=" << alpha << RESET << std::endl;
            return FAILED;
        }

        if (iter % 2) // to avoid copying operations
        {
            do
            {
                x_k = x_kp1 - alpha * grad_kp1;
                cost_k = objfun_(x_k, grad_k, force_return, f_data);
                invoke_count++;
                if (force_return)
                    return RETURN_BY_ORDER;
                alpha *= 0.5;
            } while (cost_k >
                cost_kp1 - 1e-4 * alpha * grad_kp1.transpose() * grad_kp1); // Armijo condition

            if (grad_k.norm() < min_grad_)
            {
                opt_f = cost_k;
                return FIND_MIN;
            }
        }
        else
        {
            do
            {
                x_kp1 = x_k - alpha * grad_k;
                cost_kp1 = objfun_(x_kp1, grad_kp1, force_return, f_data);
                invoke_count++;
                if (force_return)
                    return RETURN_BY_ORDER;
                alpha *= 0.5;
            } while (
                cost_kp1 > cost_k - 1e-4 * alpha * grad_k.transpose() * grad_k); // Armijo condition

            if (grad_kp1.norm() < min_grad_)
            {
                opt_f = cost_kp1;
                return FIND_MIN;
            }
        }
    }

    opt_f = iter_limit_ % 2 ? cost_k : cost_kp1;
    return REACH_MAX_ITERATION;
}
