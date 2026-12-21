/**
 * @file scan_replan_fsm.h
 * @brief Select local goals and manage SCAN trajectory replanning.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Corrected the modification date.
 * Changed the default global lookahead distance on 2026-12-02.
 * Includes code from EGO-Planner (GPLv3).
 */
#ifndef SCAN_REPLAN_FSM_H
#define SCAN_REPLAN_FSM_H

#include <Eigen/Eigen>
#include <algorithm>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iostream>
#include <mutex>
#include <chrono>
#include <cstdint>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

#include <bspline_opt/bspline_optimizer.h>
#include <plan_env/grid_map.h>
#include <plan_env/ros2_native_dds.h>
#include <scan_planner_msgs/msg/bspline.hpp>
#include <scan_planner_msgs/msg/data_disp.hpp>
#include <plan_manage/planner_manager.h>
#include <plan_manage/reference_route.h>
#include <plan_manage/map_alignment.h>
#include <plan_manage/navigation_command_state.h>
#include <traj_utils/planning_visualization.h>

namespace scan_planner
{
class ScanReplanFsm
{
private:
    /* ---------- flag ---------- */
    enum ExecutionState
    {
        INIT,
        WAIT_TARGET,
        GEN_NEW_TRAJ,
        REPLAN_TRAJ,
        EXEC_TRAJ,
        EMERGENCY_STOP
    };

    enum NavigationMode
    {
        MANUAL_TARGET = 1,
        PRESET_TARGET = 2,
        REFERENCE_PATH = 3,
    };

    /* planning utils */
    ScanPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    scan_planner_msgs::msg::DataDisp data_disp_;

    /* parameters */
    int navi_mode_; // 1 manual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    std::vector<Eigen::Vector3d> preset_waypoints_;
    int waypoint_num_;
    double planning_horizon_;
    bool use_global_path_{false};
    bool global_path_is_body_height_{false};
    bool allow_local_fallback_{false};
    NavigationCommandState command_state_;
    double global_goal_tolerance_{0.15};
    double global_lookahead_distance_{5.0};
    double warm_start_max_position_error_m_{0.15};
    double global_height_window_{0.5};
    double global_height_slope_change_{0.20};
    double global_height_change_threshold_{0.12};
    double global_max_turn_{0.7853981633974483};
    ReferenceRoute reference_route_;
    bool reference_route_transformed_{false};
    bool reference_goal_active_{false};
    std::string reference_frame_;
    MapAlignment latest_alignment_, planning_alignment_;
    std::mutex alignment_mutex_;
    Eigen::Vector3d reference_goal_{Eigen::Vector3d::Zero()};
    double emergency_time_;
    double rviz_goal_height_;
    bool rviz_goal_use_current_height_;
    bool reject_negative_goal_z_{true};
    double self_inflation_z_up_, self_inflation_z_down_;
    double self_double_cylinder_radius_, self_double_cylinder_offset_;
    double body_height_;
    std::string self_inflation_frame_id_;

    /* planning data */
    bool trigger_, have_target_, have_odom_, have_new_target_;
    bool preset_started_{false};
    bool rviz_height_ready_;
    bool go2_execution_frozen_;
    bool warm_start_requested_{false};
    bool enable_fail_safe_;
    ExecutionState exec_state_;
    int continuously_called_times_{0};
    int replan_fail_count_{0};
    double retry_interval_{0.2};
    std::chrono::steady_clock::time_point next_retry_{};
    rclcpp::Time last_freeze_update_time_;

    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
    Eigen::Quaterniond odom_orient_;
    bool estimate_shm_body_velocity_{false};
    std::uint32_t shm_velocity_writer_pid_{0U};
    std::int64_t shm_velocity_stamp_ns_{0};
    Eigen::Vector3d shm_velocity_position_{Eigen::Vector3d::Zero()};
    std::chrono::steady_clock::time_point shm_velocity_received_at_{};
    std::optional<Eigen::Vector3d> shm_body_velocity_;

    Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
    Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
    std::vector<Eigen::Vector3d> active_waypoints_;
    int current_wp_;

    bool flag_escape_emergency_;
    std::mutex pending_odom_mutex_;
    nav_msgs::msg::Odometry::ConstSharedPtr pending_odom_;
    std::chrono::steady_clock::time_point pending_odom_received_at_{};
    std::uint32_t pending_odom_writer_pid_{0U};

    /* ROS utils */
    rclcpp::Node* node_{nullptr};
    rclcpp::TimerBase::SharedPtr exec_timer_, safety_timer_, odom_timer_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr alignment_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr go2_execution_frozen_sub_;
    rclcpp::Publisher<scan_planner_msgs::msg::Bspline>::SharedPtr bspline_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr global_body_odom_pub_;
    rclcpp::Publisher<scan_planner_msgs::msg::DataDisp>::SharedPtr data_disp_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr self_inflation_pub_;

    /* helper functions */
    bool CallReboundReplan(bool flag_use_poly_init,
        bool use_random_polynomial); // front-end and back-end method
    bool PrepareLocalTarget();
    bool OptimizeLocalTrajectory(
        bool use_polynomial, bool use_random_seed, double warm_start_time = -1.0);
    bool ReplanReferenceRoute();
    double GetWarmStartTime(const MapAlignment& previous_alignment) const;
    void SetStartStateFromOdometry();
    void UpdateShmBodyVelocity(const builtin_interfaces::msg::Time& stamp,
        std::chrono::steady_clock::time_point received_at, std::uint32_t writer_pid);
    bool CallEmergencyStop(Eigen::Vector3d stop_pos); // front-end and back-end method
    bool PlanFromCurrentTraj();
    void SetStartStateFromOdomOrCurrentTraj();

    /* return value: std::pair< Times of the same state be continuously called, current continuously
     * called state > */
    void ChangeFsmExecState(ExecutionState new_state, std::string pos_call);
    std::pair<int, ScanReplanFsm::ExecutionState> GetConsecutiveStateCallCount();
    void PrintFsmExecState();

    void PlanGlobalTrajectoryFromWaypoints();
    bool PlanGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d>& waypoints);
    bool PlanNextWaypoint();
    bool IsWaypointSequenceMode() const;
    bool AdjustGlobalTargetIfOccupied();
    void GetLocalTarget();
    bool GetReferenceLocalTarget();
    void CancelReferenceRoute();
    bool HasReachedReferenceGoal();
    bool HasReachedLocalReferenceGoal();
    bool GetCurrentMapAlignment(MapAlignment& alignment);
    void MapAlignmentCallback(const geometry_msgs::msg::TransformStamped::ConstSharedPtr& message);
    bool IsUsingGlobalPath() const;
    bool AcceptHybridCommand(
        const builtin_interfaces::msg::Time& stamp, NavigationCommandState::Mode mode);
    bool IsRetryReady() const;
    void RecordPlanningResult(bool success);
    void PublishSelfInflationMarker();
    double GetOdomYaw() const;
    double EstimateYawFromSegment(const Eigen::Vector3d& from, const Eigen::Vector3d& to) const;
    void UpdateLocalTrajTimeFreeze();

    /* ROS functions */
    void ExecFsmCallback();
    void CheckCollisionCallback();
    void RvizGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg);
    void WaypointCallback(const nav_msgs::msg::Path::ConstSharedPtr& msg);
    void PathCallback(const nav_msgs::msg::Path::ConstSharedPtr& msg);
    void OdometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& msg,
        std::chrono::steady_clock::time_point received_at, std::uint32_t writer_pid);
    void ConsumePendingOdometry();
    void Go2ExecutionFrozenCallback(const std_msgs::msg::Bool::ConstSharedPtr& msg);

    bool CheckCollision();

public:
    ScanReplanFsm(/* args */) {}

    ~ScanReplanFsm() {}

    /// Configure subscriptions and timers on a node that outlives the planner.
    void Initialize(rclcpp::Node* node);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace scan_planner

#endif // SCAN_REPLAN_FSM_H
