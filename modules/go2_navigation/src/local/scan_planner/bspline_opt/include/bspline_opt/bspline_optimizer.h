/**
 * @file bspline_optimizer.h
 * @brief Optimize collision-free B-spline control points for local planning.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Exposed only implemented optimizer operations and moved L-BFGS to the source.
 * Updated header guards and the L-BFGS include path.
 * Includes code from EGO-Planner (GPLv3).
 * Attribution and modification notice added on 2026-12-19.
 */
#ifndef BSPLINE_OPTIMIZER_H
#define BSPLINE_OPTIMIZER_H

#include <Eigen/Eigen>
#include <path_searching/dyn_a_star.h>
#include <bspline_opt/uniform_bspline.h>
#include <plan_env/grid_map.h>
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <vector>

namespace scan_planner
{
/// One column per 3D point, with per-point collision constraints.
class ControlPoints
{
public:
    double clearance;
    int size;
    Eigen::MatrixXd points;
    std::vector<std::vector<Eigen::Vector3d>>
        base_point; // The point at the start of the direction vector (collision point)
    std::vector<std::vector<Eigen::Vector3d>> direction; // Direction vector, must be normalized.
    std::vector<bool>
        flag_temp; // A flag that used in many places. Initialize it every time before using it.

    void Resize(const int size_set)
    {
        size = size_set;

        base_point.clear();
        direction.clear();
        flag_temp.clear();

        points.resize(3, size_set);
        base_point.resize(size);
        direction.resize(size);
        flag_temp.resize(size);
    }
};

/// Optimize one trajectory at a time. Set the environment and ROS parameters before planning.
class BsplineOptimizer
{
public:
    BsplineOptimizer() {}

    ~BsplineOptimizer() {}

    /// Bind the grid used to test control points and search for detours.
    void SetEnvironment(const GridMap::Ptr& env);
    /// Load optimization limits and cost weights from a non-null ROS node.
    void SetParam(rclcpp::Node* node);
    /// Copy a 3-by-N matrix with one control point per column.
    void SetControlPoints(const Eigen::MatrixXd& points);
    /// Set the positive interval between consecutive knots in seconds.
    void SetBsplineInterval(const double& ts);

    /// Initialized grid search used to obtain detours for blocked trajectory segments.
    AStar::Ptr a_star_;
    /// Reference path used when refining the control points.
    std::vector<Eigen::Vector3d> ref_pts_;

    /// Build collision constraints and return the A* detours used to initialize them.
    std::vector<std::vector<Eigen::Vector3d>> InitControlPoints(
        Eigen::MatrixXd& init_points, bool flag_first_init = true);
    /// After InitControlPoints, optimize with knot interval ts in seconds.
    /// Use the returned optimal_points only on success.
    bool BsplineOptimizeTrajRebound(Eigen::MatrixXd& optimal_points, double ts);
    /// Refine init_points with knot interval ts in seconds. Use optimal_points only on success.
    bool BsplineOptimizeTrajRefine(
        const Eigen::MatrixXd& init_points, const double ts, Eigen::MatrixXd& optimal_points);

    /// Return the spline order loaded by SetParam.
    inline int GetOrder(void)
    {
        return order_;
    }

private:
    GridMap::Ptr grid_map_;

    enum OptimizationStopReason
    {
        DONT_STOP,
        STOP_FOR_REBOUND,
        STOP_FOR_ERROR
    } force_stop_type_;

    // main input
    double bspline_interval_; // B-spline knot span
    Eigen::Vector3d end_pt_;  // end of the trajectory
    //
    std::vector<Eigen::Vector3d> guide_pts_; // geometric guiding path points, N-6
    std::vector<Eigen::Vector3d> waypoints_; // waypts constraints
    std::vector<int> waypt_idx_;             // waypts constraints index
                                             //
    int max_num_id_, max_time_id_;           // stopping criteria
    int cost_function_;                      // used to determine objective function
    double start_time_;                      // global time for moving obstacles

    /* optimization parameters */
    int order_;                    // bspline degree
    double lambda1_;               // jerk smoothness weight
    double lambda2_, new_lambda2_; // distance weight
    double lambda3_;               // feasibility weight
    double lambda4_;               // curve fitting
    int a;
    //
    double dist0_;             // safe distance
    double max_vel_, max_acc_; // dynamic limits

    int variable_num_;              // optimization variables
    int iter_num_;                  // iteration of the solver
    Eigen::VectorXd best_variable_; //
    double min_cost_;               //

    ControlPoints cps_;

    /* cost function */
    /* calculate each part of cost function with control points q as input */

    static double CostFunction(
        const std::vector<double>& x, std::vector<double>& grad, void* func_data);
    void CombineCost(const std::vector<double>& x, std::vector<double>& grad, double& cost);

    // q contains all control points
    void CalcSmoothnessCost(const Eigen::MatrixXd& q, double& cost, Eigen::MatrixXd& gradient,
        bool falg_use_jerk = true);
    void CalcFeasibilityCost(const Eigen::MatrixXd& q, double& cost, Eigen::MatrixXd& gradient);
    void CalcDistanceCostRebound(const Eigen::MatrixXd& q, double& cost, Eigen::MatrixXd& gradient,
        int iter_num, double smoothness_cost);
    void CalcFitnessCost(const Eigen::MatrixXd& q, double& cost, Eigen::MatrixXd& gradient);
    bool CheckCollisionAndRebound(void);
    double EstimateSegmentYaw(const Eigen::Vector3d& from, const Eigen::Vector3d& to) const;
    double EstimateControlPointYaw(const Eigen::MatrixXd& q, int id) const;

    static int EarlyExit(void* func_data, const double* x, const double* g, const double fx,
        const double xnorm, const double gnorm, const double step, int n, int k, int ls);
    static double CostFunctionRebound(void* func_data, const double* x, double* grad, const int n);
    static double CostFunctionRefine(void* func_data, const double* x, double* grad, const int n);

    bool ReboundOptimize();
    bool RefineOptimize();
    void CombineCostRebound(const double* x, double* grad, double& f_combine, const int n);
    void CombineCostRefine(const double* x, double* grad, double& f_combine, const int n);

    /* for benchmark evaluation only */
public:
    typedef std::unique_ptr<BsplineOptimizer> Ptr;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace scan_planner
#endif // BSPLINE_OPTIMIZER_H
