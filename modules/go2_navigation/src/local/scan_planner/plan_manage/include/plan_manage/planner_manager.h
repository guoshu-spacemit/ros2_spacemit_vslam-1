/**
 * @file planner_manager.h
 * @brief Build and validate local trajectories and their reference paths.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Corrected the modification date.
 * Added spline warm-start parameters on 2026-12-01.
 * Includes code from EGO-Planner (GPLv3).
 */
#ifndef PLANNER_MANAGER_H
#define PLANNER_MANAGER_H

#include <stdlib.h>

#include <bspline_opt/bspline_optimizer.h>
#include <bspline_opt/uniform_bspline.h>
#include <plan_env/grid_map.h>
#include <plan_manage/plan_container.h>
#include <rclcpp/rclcpp.hpp>
#include <traj_utils/planning_visualization.h>

namespace scan_planner
{
/// Coordinate occupancy updates and local B-spline planning for one ROS node.
class ScanPlannerManager
{
public:
    ScanPlannerManager();
    ~ScanPlannerManager();

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    // Use warm_start_time (seconds into the active spline) when polynomial initialization is off.
    bool ReboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
        Eigen::Vector3d start_acc, Eigen::Vector3d end_pt, Eigen::Vector3d end_vel,
        bool use_polynomial_init, bool use_random_polynomial, double warm_start_time = -1.0);
    /// Install a stationary trajectory at stop_pos and report success.
    bool EmergencyStop(Eigen::Vector3d stop_pos);
    /// Fit the global trajectory to endpoint positions, velocities and accelerations.
    bool PlanGlobalTraj(const Eigen::Vector3d& start_pos, const Eigen::Vector3d& start_vel,
        const Eigen::Vector3d& start_acc, const Eigen::Vector3d& end_pos,
        const Eigen::Vector3d& end_vel, const Eigen::Vector3d& end_acc);
    /// Fit the global trajectory through waypoints in the common map frame.
    bool PlanGlobalTrajWaypoints(const Eigen::Vector3d& start_pos, const Eigen::Vector3d& start_vel,
        const Eigen::Vector3d& start_acc, const std::vector<Eigen::Vector3d>& waypoints,
        const Eigen::Vector3d& end_vel, const Eigen::Vector3d& end_acc);

    /// Load parameters and connect the map and optimizer. Visualization is optional.
    void InitPlanModules(rclcpp::Node* node, PlanningVisualization::Ptr vis = nullptr);

    PlanParameters pp_;
    LocalTrajData local_data_;
    GlobalTrajData global_data_;
    GridMap::Ptr grid_map_;

private:
    rclcpp::Node* node_{nullptr};
    /* main planning algorithms & modules */
    PlanningVisualization::Ptr visualization_;

    BsplineOptimizer::Ptr bspline_optimizer_rebound_;

    int continuous_failures_count_{0};

    void UpdateTrajInfo(const UniformBspline& position_traj, const rclcpp::Time time_now);
    bool CheckDynamicFeasibility(UniformBspline position_traj);

    void ReparamBspline(UniformBspline& bspline, std::vector<Eigen::Vector3d>& start_end_derivative,
        double ratio, Eigen::MatrixXd& ctrl_pts, double& dt, double& time_inc);

    bool RefineTrajAlgo(UniformBspline& traj, std::vector<Eigen::Vector3d>& start_end_derivative,
        double ratio, double& ts, Eigen::MatrixXd& optimal_control_points, bool anchor_start);

public:
    typedef std::unique_ptr<ScanPlannerManager> Ptr;
};
} // namespace scan_planner

#endif // PLANNER_MANAGER_H
