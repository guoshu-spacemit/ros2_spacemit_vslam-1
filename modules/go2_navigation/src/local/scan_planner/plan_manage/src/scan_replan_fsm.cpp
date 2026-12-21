/**
 * @file scan_replan_fsm.cpp
 * @brief Select local goals and manage SCAN trajectory replanning.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Inherit the ROS domain for native DDS by default.
 * Updated trajectory reuse on 2026-12-01 and route lookahead on 2026-12-02.
 * Includes code from EGO-Planner (GPLv3).
 */
#include <algorithm>
#include <plan_manage/scan_replan_fsm.h>
#include <plan_manage/body_plane_projection.h>
#include <plan_manage/local_target_velocity.h>
#include <cmath>
#include <stdexcept>

namespace
{
using SteadyClock = std::chrono::steady_clock;
constexpr auto kMaxShmVelocityAge = std::chrono::milliseconds(350);
constexpr auto kMinShmPoseInterval = std::chrono::milliseconds(5);
constexpr double kShmVelocityTimeConstantS = 0.12;
constexpr double kMaxShmPoseStepM = 0.5;
constexpr double kMinShmOutlierSpeedMps = 2.0;
constexpr double kShmOutlierSpeedLimitFactor = 3.0;
constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;

template <typename T>
T LoadParameter(rclcpp::Node* node, const std::string& name, const T& default_value)
{
    if (!node->has_parameter(name))
        node->declare_parameter<T>(name, default_value);
    return node->get_parameter(name).get_value<T>();
}
} // namespace

namespace scan_planner
{
void ScanReplanFsm::Initialize(rclcpp::Node* node)
{
    node_ = node;
    current_wp_ = 0;
    exec_state_ = ExecutionState::INIT;
    trigger_ = false;
    have_target_ = false;
    have_odom_ = false;
    have_new_target_ = false;
    rviz_height_ready_ = false;
    go2_execution_frozen_ = false;
    flag_escape_emergency_ = true;
    replan_fail_count_ = 0;
    last_freeze_update_time_ = node_->now();

    /*  fsm param  */
    navi_mode_ = LoadParameter<int>(node_, "fsm.navi_mode", -1);
    use_global_path_ = LoadParameter<bool>(node_, "fsm.use_global_path", false);
    global_path_is_body_height_ =
        LoadParameter<bool>(node_, "fsm.global_path_is_body_height", false);
    allow_local_fallback_ = LoadParameter<bool>(node_, "fsm.allow_local_fallback", false);
    if (allow_local_fallback_ && !use_global_path_)
        throw std::runtime_error("fsm.allow_local_fallback requires fsm.use_global_path");
    global_goal_tolerance_ = LoadParameter<double>(node_, "fsm.global_goal_tolerance", 0.15);
    global_lookahead_distance_ = LoadParameter<double>(node_, "fsm.global_lookahead_distance", 5.0);
    warm_start_max_position_error_m_ =
        LoadParameter<double>(node_, "fsm.warm_start_max_position_error_m", 0.15);
    if (!std::isfinite(warm_start_max_position_error_m_) || warm_start_max_position_error_m_ < 0.0)
        throw std::runtime_error(
            "fsm.warm_start_max_position_error_m must be finite and non-negative");
    global_height_window_ = LoadParameter<double>(node_, "fsm.global_height_window", 0.5);
    global_height_slope_change_ =
        LoadParameter<double>(node_, "fsm.global_height_slope_change", 0.20);
    global_height_change_threshold_ =
        LoadParameter<double>(node_, "fsm.global_height_change_threshold", 0.12);
    // Kept for existing parameter files; XY turns no longer truncate global windows.
    global_max_turn_ = LoadParameter<double>(node_, "fsm.global_max_turn", 0.7853981633974483);
    if (use_global_path_ && navi_mode_ != NavigationMode::REFERENCE_PATH)
        throw std::runtime_error("fsm.use_global_path requires fsm.navi_mode=3");
    if (use_global_path_ &&
        (!std::isfinite(global_goal_tolerance_) || global_goal_tolerance_ <= 0.0 ||
            !std::isfinite(global_lookahead_distance_) || global_lookahead_distance_ <= 0.0 ||
            !std::isfinite(global_height_window_) || global_height_window_ <= 0.0 ||
            !std::isfinite(global_height_slope_change_) || global_height_slope_change_ <= 0.0 ||
            !std::isfinite(global_height_change_threshold_) ||
            global_height_change_threshold_ <= 0.0))
        throw std::runtime_error("global goal tolerance, lookahead and height-transition "
                                "parameters must be finite and positive");
    replan_thresh_ = LoadParameter<double>(node_, "fsm.thresh_replan", -1.0);
    no_replan_thresh_ = LoadParameter<double>(node_, "fsm.thresh_no_replan", -1.0);
    planning_horizon_ = LoadParameter<double>(node_, "fsm.planning_horizon", -1.0);
    emergency_time_ = LoadParameter<double>(node_, "fsm.emergency_time", 1.0);
    rviz_goal_height_ = LoadParameter<double>(node_, "fsm.rviz_goal_height", 0.30);
    rviz_goal_use_current_height_ =
        LoadParameter<bool>(node_, "fsm.rviz_goal_use_current_height", false);
    reject_negative_goal_z_ = LoadParameter<bool>(node_, "fsm.reject_negative_goal_z", true);
    if (!std::isfinite(rviz_goal_height_))
        throw std::runtime_error("fsm.rviz_goal_height must be finite");
    enable_fail_safe_ = LoadParameter<bool>(node_, "fsm.fail_safe", true);
    retry_interval_ = LoadParameter<double>(node_, "fsm.retry_interval", 0.2);
    if (!std::isfinite(retry_interval_) || retry_interval_ <= 0.0)
        throw std::runtime_error("fsm.retry_interval must be finite and positive");
    self_inflation_z_up_ = LoadParameter<double>(node_, "grid_map.obstacles_inflation_z_up", 0.0);
    self_inflation_z_down_ =
        LoadParameter<double>(node_, "grid_map.obstacles_inflation_z_down", 0.0);
    self_double_cylinder_radius_ =
        LoadParameter<double>(node_, "grid_map.double_cylinder_radius", 0.0);
    self_double_cylinder_offset_ =
        LoadParameter<double>(node_, "grid_map.double_cylinder_offset", 0.0);
    body_height_ = LoadParameter<double>(node_, "grid_map.body_height", 0.4);
    self_inflation_frame_id_ = LoadParameter<std::string>(node_, "grid_map.frame_id", "world");
    reference_frame_ =
        LoadParameter<std::string>(node_, "fsm.reference_frame", self_inflation_frame_id_);
    if (reference_frame_.empty())
        reference_frame_ = self_inflation_frame_id_;
    if (reference_frame_ != self_inflation_frame_id_)
    {
        const auto alignment_topic = LoadParameter<std::string>(
            node_, "fsm.reference_alignment_topic", "/navigation/map_to_odom");
        alignment_sub_ = node_->create_subscription<geometry_msgs::msg::TransformStamped>(
            alignment_topic, rclcpp::QoS(1).reliable().transient_local(),
            std::bind(&ScanReplanFsm::MapAlignmentCallback, this, std::placeholders::_1));
    }

    if (navi_mode_ == NavigationMode::PRESET_TARGET)
    {
        const auto flat_waypoints = LoadParameter<std::vector<double>>(node_, "fsm.waypoints", {});
        if (flat_waypoints.empty() || flat_waypoints.size() % 3 != 0)
            throw std::runtime_error(
                "navi_mode=2 requires non-empty fsm.waypoints with x,y,z triples");
        waypoint_num_ = static_cast<int>(flat_waypoints.size() / 3);
        preset_waypoints_.resize(waypoint_num_);
        for (int i = 0; i < waypoint_num_; i++)
        {
            preset_waypoints_[i] = Eigen::Vector3d(
                flat_waypoints[3 * i], flat_waypoints[3 * i + 1], flat_waypoints[3 * i + 2]);
        }
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(node_));
    planner_manager_.reset(new ScanPlannerManager);
    planner_manager_->InitPlanModules(node_, visualization_);
    estimate_shm_body_velocity_ =
        use_global_path_ && node_->get_parameter("grid_map.use_navigation_shm").as_bool();
    if (use_global_path_ &&
        (!std::isfinite(planning_horizon_) || planning_horizon_ <= 0.0 ||
            !std::isfinite(planner_manager_->pp_.max_vel_) ||
            planner_manager_->pp_.max_vel_ <= 0.0 ||
            !std::isfinite(planner_manager_->pp_.max_acc_) ||
            planner_manager_->pp_.max_acc_ <= 0.0 ||
            !std::isfinite(planner_manager_->pp_.ctrl_pt_dist) ||
            planner_manager_->pp_.ctrl_pt_dist <= 0.0))
        throw std::runtime_error("global route mode requires positive horizon, velocity, "
                                "acceleration and control-point spacing");

    /* callback */
    exec_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(10), std::bind(&ScanReplanFsm::ExecFsmCallback, this));
    safety_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(50), std::bind(&ScanReplanFsm::CheckCollisionCallback, this));
    if (!node_->has_parameter("dds.body_pose_topic"))
        node_->declare_parameter<std::string>("dds.body_pose_topic", "/go2/odom");
    if (!node_->has_parameter("dds.domain_id"))
        node_->declare_parameter<int>("dds.domain_id",
            static_cast<int>(node_->get_node_base_interface()->get_context()->get_domain_id()));
    planner_manager_->grid_map_->SetBodyPoseCallback(
        [this](nav_msgs::msg::Odometry::ConstSharedPtr message)
        {
            std::lock_guard<std::mutex> lock(pending_odom_mutex_);
            pending_odom_ = std::move(message);
            pending_odom_received_at_ = SteadyClock::now();
            pending_odom_writer_pid_ = planner_manager_->grid_map_->BodyPoseWriterPid();
        });
    odom_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(5), std::bind(&ScanReplanFsm::ConsumePendingOdometry, this));
    go2_execution_frozen_sub_ =
        node_->create_subscription<std_msgs::msg::Bool>("planning/go2_execution_frozen", 10,
            std::bind(&ScanReplanFsm::Go2ExecutionFrozenCallback, this, std::placeholders::_1));

    bspline_pub_ = node_->create_publisher<scan_planner_msgs::msg::Bspline>("planning/bspline", 10);
    if (use_global_path_)
        global_body_odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
            "planning/body_odom", rclcpp::SensorDataQoS());
    data_disp_pub_ =
        node_->create_publisher<scan_planner_msgs::msg::DataDisp>("planning/data_display", 100);
    self_inflation_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
        "self_inflation", rclcpp::QoS(1).reliable().transient_local());

    if (navi_mode_ == NavigationMode::MANUAL_TARGET)
        goal_sub_ =
            node_->create_subscription<geometry_msgs::msg::PoseStamped>("move_base_simple/goal", 1,
                std::bind(&ScanReplanFsm::RvizGoalCallback, this, std::placeholders::_1));
    if (navi_mode_ == NavigationMode::REFERENCE_PATH)
    {
        auto path_qos = rclcpp::QoS(1);
        if (use_global_path_)
            path_qos.reliable().transient_local();
        path_sub_ = node_->create_subscription<nav_msgs::msg::Path>("initial_path", path_qos,
            std::bind(&ScanReplanFsm::PathCallback, this, std::placeholders::_1));
    }
    else if (navi_mode_ == NavigationMode::PRESET_TARGET)
        RCLCPP_INFO(node_->get_logger(),
            "Preset waypoint mode will start after the first odometry message");
    else if (navi_mode_ != NavigationMode::MANUAL_TARGET)
        throw std::runtime_error("fsm.navi_mode must be 1, 2, or 3");
    if (allow_local_fallback_)
        goal_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
            "move_base_simple/goal", rclcpp::QoS(1).reliable(),
            std::bind(&ScanReplanFsm::RvizGoalCallback, this, std::placeholders::_1));
}

void ScanReplanFsm::ConsumePendingOdometry()
{
    nav_msgs::msg::Odometry::ConstSharedPtr message;
    SteadyClock::time_point received_at;
    std::uint32_t writer_pid;
    {
        std::lock_guard<std::mutex> lock(pending_odom_mutex_);
        message = std::move(pending_odom_);
        received_at = pending_odom_received_at_;
        writer_pid = pending_odom_writer_pid_;
    }
    if (message)
        OdometryCallback(message, received_at, writer_pid);
}

void ScanReplanFsm::PlanGlobalTrajectoryFromWaypoints()
{
    std::vector<Eigen::Vector3d> wps = preset_waypoints_;

    for (size_t i = 0; i < wps.size(); i++)
    {
        visualization_->DisplayGoalPoint(wps[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
    }

    active_waypoints_ = wps;
    current_wp_ = 0;
    trigger_ = true;
    init_pt_ = odom_pos_;

    if (PlanNextWaypoint())
    {
        ChangeFsmExecState(GEN_NEW_TRAJ, "TRIG");
    }
    else
    {
        RCLCPP_ERROR(
            node_->get_logger(), "Unable to generate global trajectory to first preset waypoint");
    }
}

void ScanReplanFsm::RvizGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
{
    if (!msg)
        return;
    const bool reference_goal =
        reference_frame_ != self_inflation_frame_id_ && msg->header.frame_id == reference_frame_;
    if (!reference_goal && msg->header.frame_id != self_inflation_frame_id_)
    {
        RCLCPP_WARN(node_->get_logger(), "Ignore goal in unsupported frame '%s'",
            msg->header.frame_id.c_str());
        return;
    }
    if (!rviz_height_ready_)
    {
        RCLCPP_WARN(node_->get_logger(), "Ignore RViz goal before receiving initial body pose");
        return;
    }
    const auto& position = msg->pose.position;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z))
    {
        RCLCPP_WARN(node_->get_logger(), "Ignore goal with non-finite coordinates");
        return;
    }
    MapAlignment alignment;
    if (reference_goal && !GetCurrentMapAlignment(alignment))
    {
        RCLCPP_WARN(node_->get_logger(),
            "Ignore reference-frame goal before receiving its coordinate transform");
        return;
    }
    if (!reference_goal && reject_negative_goal_z_ && position.z < -0.1)
        return;
    if (allow_local_fallback_)
    {
        if (!AcceptHybridCommand(msg->header.stamp, NavigationCommandState::Mode::kLocalGoal))
            return;
        CancelReferenceRoute();
        command_state_.SetMode(NavigationCommandState::Mode::kLocalGoal);
        RCLCPP_INFO(node_->get_logger(), "Local fallback goal accepted");
    }
    reference_goal_active_ = reference_goal;
    auto local_goal = *msg;
    if (reference_goal)
    {
        // Height belongs to the input reference frame, never an unconverted odom Z.
        const double goal_z =
            rviz_goal_use_current_height_ ? alignment.PointToMap(odom_pos_).z() : rviz_goal_height_;
        reference_goal_ = Eigen::Vector3d(position.x, position.y, goal_z);
        planning_alignment_ = alignment;
        const Eigen::Vector3d goal = alignment.PointToOdom(reference_goal_);
        local_goal.header.frame_id = self_inflation_frame_id_;
        local_goal.pose.position.x = goal.x();
        local_goal.pose.position.y = goal.y();
        local_goal.pose.position.z = goal.z();
    }
    auto path = std::make_shared<nav_msgs::msg::Path>();
    path->header = local_goal.header;
    path->poses.push_back(local_goal);
    WaypointCallback(path);
}

void ScanReplanFsm::WaypointCallback(const nav_msgs::msg::Path::ConstSharedPtr& msg)
{
    if (!msg || msg->poses.empty())
    {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 1000, "Empty waypoint message; ignoring");
        return;
    }

    if (!reference_goal_active_ && reject_negative_goal_z_ && msg->poses[0].pose.position.z < -0.1)
        return;

    std::cout << "Triggered!" << std::endl;
    trigger_ = true;
    init_pt_ = odom_pos_;

    bool success = false;
    const double goal_height = reference_goal_active_ ? msg->poses[0].pose.position.z
        : rviz_goal_use_current_height_               ? odom_pos_.z()
                                                        : rviz_goal_height_;
    end_pt_ << msg->poses[0].pose.position.x, msg->poses[0].pose.position.y, goal_height;
    RCLCPP_INFO(node_->get_logger(), "RViz goal accepted at [%.2f, %.2f, %.2f] (%s height)",
        end_pt_.x(), end_pt_.y(), end_pt_.z(),
        rviz_goal_use_current_height_ ? "current odom" : "fixed parameter");
    // end_pt_ << msg->poses[0].pose.position.x, msg->poses[0].pose.position.y, 2.0;
    success = planner_manager_->PlanGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(),
        end_pt_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (success)
        success = AdjustGlobalTargetIfOccupied();

    visualization_->DisplayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    if (success)
    {
        /*** display ***/
        constexpr double kStepSizeSeconds = 0.1;
        int i_end = floor(planner_manager_->global_data_.global_duration_ / kStepSizeSeconds);
        std::vector<Eigen::Vector3d> global_traj(i_end);
        for (int i = 0; i < i_end; i++)
        {
            global_traj[i] =
                planner_manager_->global_data_.global_traj_.Evaluate(i * kStepSizeSeconds);
        }

        end_vel_.setZero();
        have_target_ = true;
        have_new_target_ = true;

        /*** FSM ***/
        if (exec_state_ == WAIT_TARGET)
            ChangeFsmExecState(GEN_NEW_TRAJ, "TRIG");
        else if (exec_state_ == EXEC_TRAJ)
            ChangeFsmExecState(REPLAN_TRAJ, "TRIG");

        visualization_->DisplayGlobalPathList(global_traj, 0.1, 0);
    }
    else
    {
        RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory");
    }
}

bool ScanReplanFsm::PlanGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d>& waypoints)
{
    if (waypoints.empty())
    {
        RCLCPP_WARN(node_->get_logger(), "No waypoint supplied for global trajectory");
        return false;
    }

    end_pt_ = waypoints.back();

    for (size_t i = 0; i < waypoints.size(); i++)
    {
        visualization_->DisplayGoalPoint(waypoints[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
    }

    bool success = planner_manager_->PlanGlobalTrajWaypoints(odom_pos_, odom_vel_,
        Eigen::Vector3d::Zero(), waypoints, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (!success)
    {
        RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from waypoints");
        return false;
    }

    if (!AdjustGlobalTargetIfOccupied())
        return false;

    constexpr double kStepSizeSeconds = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / kStepSizeSeconds);
    std::vector<Eigen::Vector3d> global_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
        global_traj[i] = planner_manager_->global_data_.global_traj_.Evaluate(i * kStepSizeSeconds);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->DisplayGlobalPathList(global_traj, 0.1, 0);
    visualization_->DisplayGoalPoint(
        end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, static_cast<int>(waypoints.size()) - 1);

    return true;
}

bool ScanReplanFsm::PlanNextWaypoint()
{
    if (current_wp_ < 0 || current_wp_ >= (int)active_waypoints_.size())
    {
        RCLCPP_WARN(node_->get_logger(), "[navi_mode=%d] No active waypoint to plan", navi_mode_);
        return false;
    }

    end_pt_ = active_waypoints_[current_wp_];
    SetStartStateFromOdomOrCurrentTraj();

    bool success = planner_manager_->PlanGlobalTraj(start_pt_, start_vel_, start_acc_, end_pt_,
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (!success)
    {
        RCLCPP_ERROR(node_->get_logger(),
            "[navi_mode=%d] Unable to generate trajectory to waypoint %d", navi_mode_,
            current_wp_ + 1);
        return false;
    }

    if (!AdjustGlobalTargetIfOccupied())
        return false;

    constexpr double kStepSizeSeconds = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / kStepSizeSeconds);
    std::vector<Eigen::Vector3d> global_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
        global_traj[i] = planner_manager_->global_data_.global_traj_.Evaluate(i * kStepSizeSeconds);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->DisplayGlobalPathList(global_traj, 0.1, 0);
    visualization_->DisplayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, current_wp_);
    RCLCPP_INFO(node_->get_logger(),
        "[navi_mode=%d] Planning to waypoint %d/%zu: [%.2f, %.2f, %.2f]", navi_mode_,
        current_wp_ + 1, active_waypoints_.size(), end_pt_(0), end_pt_(1), end_pt_(2));

    return true;
}

bool ScanReplanFsm::IsWaypointSequenceMode() const
{
    return navi_mode_ == NavigationMode::PRESET_TARGET;
}

bool ScanReplanFsm::AdjustGlobalTargetIfOccupied()
{
    auto map = planner_manager_->grid_map_;
    auto& global_data = planner_manager_->global_data_;
    const double duration = global_data.global_duration_;
    if (!map || duration < 1e-3)
        return true;
    auto map_lock = map->LockForPlanning();

    constexpr double kSampleIntervalSeconds = 0.05;
    const int sample_num =
        std::max(1, static_cast<int>(std::ceil(duration / kSampleIntervalSeconds)));
    const Eigen::Vector3d final_pt = global_data.global_traj_.Evaluate(duration);
    const Eigen::Vector3d final_prev =
        global_data.global_traj_.Evaluate(duration * (sample_num - 1) / sample_num);
    const int final_occ =
        map->GetInflateOccupancy(final_pt, EstimateYawFromSegment(final_prev, final_pt));
    if (final_occ <= 0)
        return true;

    for (int i = sample_num; i >= 0; --i)
    {
        const double t = duration * i / sample_num;
        const double prev_t = duration * std::max(0, i - 1) / sample_num;
        const Eigen::Vector3d pt = global_data.global_traj_.Evaluate(t);
        const Eigen::Vector3d prev_pt = global_data.global_traj_.Evaluate(prev_t);

        if (map->GetInflateOccupancy(pt, EstimateYawFromSegment(prev_pt, pt)) == 0)
        {
            const Eigen::Vector3d raw_end = end_pt_;
            end_pt_ = pt;
            if (reference_goal_active_ && (end_pt_ - raw_end).norm() > 1e-9)
                reference_goal_ = planning_alignment_.PointToMap(end_pt_);
            global_data.global_duration_ = t;
            global_data.last_progress_time_ = std::min(global_data.last_progress_time_, t);
            RCLCPP_WARN(node_->get_logger(),
                "Target [%.2f, %.2f, %.2f] is occupied; using [%.2f, %.2f, %.2f]", raw_end(0),
                raw_end(1), raw_end(2), end_pt_(0), end_pt_(1), end_pt_(2));
            return true;
        }
    }

    RCLCPP_ERROR(node_->get_logger(),
        "Target is occupied and no collision-free point was found on the global trajectory");
    return false;
}

void ScanReplanFsm::PathCallback(const nav_msgs::msg::Path::ConstSharedPtr& msg)
{
    if (use_global_path_)
    {
        if (allow_local_fallback_)
        {
            if (!msg)
                return;
            const auto mode = msg->poses.empty() ? NavigationCommandState::Mode::kWaiting
                                                : NavigationCommandState::Mode::kGlobalRoute;
            if (!AcceptHybridCommand(msg->header.stamp, mode))
                return;
            if (msg->header.frame_id != self_inflation_frame_id_ &&
                msg->header.frame_id != reference_frame_)
            {
                RCLCPP_WARN(node_->get_logger(),
                    "Reject hybrid path in a different planning frame; stopping");
                CancelReferenceRoute();
                return;
            }
        }
        if (!msg || msg->poses.empty())
        {
            CancelReferenceRoute();
            return;
        }
        ReferenceRoute candidate;
        candidate.ConfigureHeightTransitions(
            global_height_window_, global_height_slope_change_, global_height_change_threshold_);
        std::string error;
        const bool transformed = msg->header.frame_id != self_inflation_frame_id_;
        const auto& path_frame = transformed ? reference_frame_ : self_inflation_frame_id_;
        if (!candidate.SetPath(*msg, path_frame, body_height_, global_path_is_body_height_, error))
        {
            RCLCPP_ERROR(node_->get_logger(), "Reject global route: %s", error.c_str());
            CancelReferenceRoute();
            return;
        }
        reference_route_ = std::move(candidate);
        warm_start_requested_ = false;
        reference_route_transformed_ = transformed;
        reference_goal_active_ = false;
        MapAlignment alignment;
        const bool aligned = !transformed || GetCurrentMapAlignment(alignment);
        end_pt_ = transformed && aligned
            ? alignment.PointToOdom(reference_route_.GetPoints().back())
            : reference_route_.GetPoints().back();
        end_vel_.setZero();
        trigger_ = true;
        have_target_ = true;
        have_new_target_ = true;
        RecordPlanningResult(true);
        if (aligned)
        {
            auto local_visual = reference_route_.GetPoints();
            if (transformed)
                for (auto& point : local_visual)
                    point = alignment.PointToOdom(point);
            visualization_->DisplayGlobalPathList(local_visual, 0.1, 0);
            visualization_->DisplayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);
        }
        // Replace the rolling goal like a normal local goal. Keep the current
        // trajectory until the ordinary local planner publishes its replacement.
        if (have_odom_)
            ChangeFsmExecState(
                exec_state_ == EXEC_TRAJ || exec_state_ == REPLAN_TRAJ ? REPLAN_TRAJ : GEN_NEW_TRAJ,
                "GLOBAL_ROUTE");
        RCLCPP_INFO(node_->get_logger(), "Accepted global route: %zu points, %.2f m (%s)",
            reference_route_.GetPoints().size(), reference_route_.GetLength(),
            global_path_is_body_height_ ? "body XYZ unchanged" : "ground Z + body height");
        return;
    }
    if (!msg || msg->poses.empty())
    {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
            "Received empty initial_path; ignoring");
        return;
    }

    trigger_ = true;

    std::vector<Eigen::Vector3d> waypoints;
    waypoints.reserve(msg->poses.size());

    for (const auto& pose_stamped : msg->poses)
    {
        Eigen::Vector3d wp;
        wp(0) = pose_stamped.pose.position.x;
        wp(1) = pose_stamped.pose.position.y;
        wp(2) = pose_stamped.pose.position.z + body_height_; // Adjust for body height
        waypoints.push_back(wp);
    }
    bool success = PlanGlobalTrajByWaypoints(waypoints);

    if (success)
    {
        /*** FSM ***/
        if (exec_state_ == WAIT_TARGET)
        {
            ChangeFsmExecState(GEN_NEW_TRAJ, "TRIG");
        }
        else if (exec_state_ == EXEC_TRAJ)
        {
            ChangeFsmExecState(REPLAN_TRAJ, "TRIG");
        }

        RCLCPP_INFO(node_->get_logger(), "Reference path accepted");
    }
    else
    {
        RCLCPP_ERROR(
            node_->get_logger(), "Unable to generate global trajectory from reference path");
    }
}

void ScanReplanFsm::OdometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& msg,
    SteadyClock::time_point received_at, std::uint32_t writer_pid)
{
    if (global_body_odom_pub_)
        global_body_odom_pub_->publish(*msg);
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    if ((navi_mode_ == NavigationMode::MANUAL_TARGET || allow_local_fallback_) &&
        !rviz_height_ready_)
    {
        rviz_height_ready_ = true;
        if (rviz_goal_use_current_height_)
            RCLCPP_INFO(node_->get_logger(), "RViz goal height mode: current odom z");
        else
            RCLCPP_INFO(node_->get_logger(), "RViz goal height mode: fixed parameter %.3f m",
                rviz_goal_height_);
    }

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;
    if (estimate_shm_body_velocity_)
        UpdateShmBodyVelocity(msg->header.stamp, received_at, writer_pid);

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    have_odom_ = true;
    PublishSelfInflationMarker();
    if (navi_mode_ == NavigationMode::PRESET_TARGET && !preset_started_)
    {
        preset_started_ = true;
        PlanGlobalTrajectoryFromWaypoints();
    }
}

void ScanReplanFsm::Go2ExecutionFrozenCallback(const std_msgs::msg::Bool::ConstSharedPtr& msg)
{
    go2_execution_frozen_ = msg->data;
}

void ScanReplanFsm::UpdateLocalTrajTimeFreeze()
{
    const rclcpp::Time now = node_->now();
    double dt = (now - last_freeze_update_time_).seconds();
    last_freeze_update_time_ = now;

    if (dt <= 0.0 || dt > 0.2)
        return;

    LocalTrajData* info = &planner_manager_->local_data_;
    if (go2_execution_frozen_ && info->start_time_.seconds() > 1e-5)
        info->start_time_ += rclcpp::Duration::from_seconds(dt);
}

double ScanReplanFsm::GetOdomYaw() const
{
    Eigen::Vector3d heading = odom_orient_.toRotationMatrix().col(0);
    if (heading.head<2>().squaredNorm() < 1e-8)
        return 0.0;
    return std::atan2(heading(1), heading(0));
}

double ScanReplanFsm::EstimateYawFromSegment(
    const Eigen::Vector3d& from, const Eigen::Vector3d& to) const
{
    Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
    if (diff.squaredNorm() < 1e-8)
        return GetOdomYaw();
    return std::atan2(diff(1), diff(0));
}

void ScanReplanFsm::PublishSelfInflationMarker()
{
    const double radius = std::max(0.0, self_double_cylinder_radius_);
    const double z_up = std::max(0.0, self_inflation_z_up_);
    const double z_down = std::max(0.0, self_inflation_z_down_);
    const double height = std::max(1e-3, z_up + z_down);

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = self_inflation_frame_id_.empty() ? "world" : self_inflation_frame_id_;
    marker.header.stamp = node_->now();
    marker.ns = "self_inflation";
    marker.type = visualization_msgs::msg::Marker::CYLINDER;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 2.0 * radius;
    marker.scale.y = 2.0 * radius;
    marker.scale.z = height;
    marker.color.r = 0.1;
    marker.color.g = 0.6;
    marker.color.b = 1.0;
    marker.color.a = 0.4;
    marker.lifetime = rclcpp::Duration::from_seconds(0.2);

    Eigen::Vector3d center = odom_pos_;
    center(2) += 0.5 * (z_up - z_down);

    Eigen::Vector3d heading(std::cos(GetOdomYaw()), std::sin(GetOdomYaw()), 0.0);
    Eigen::Vector3d front = center + self_double_cylinder_offset_ * heading;
    Eigen::Vector3d rear = center - self_double_cylinder_offset_ * heading;

    marker.id = 0;
    marker.pose.position.x = front(0);
    marker.pose.position.y = front(1);
    marker.pose.position.z = front(2);
    self_inflation_pub_->publish(marker);

    marker.id = 1;
    marker.pose.position.x = rear(0);
    marker.pose.position.y = rear(1);
    marker.pose.position.z = rear(2);
    self_inflation_pub_->publish(marker);
}

void ScanReplanFsm::ChangeFsmExecState(ExecutionState new_state, std::string pos_call)
{
    if (new_state == exec_state_)
        continuously_called_times_++;
    else
        continuously_called_times_ = 1;

    exec_state_ = new_state;
    (void)pos_call;
}

std::pair<int, ScanReplanFsm::ExecutionState> ScanReplanFsm::GetConsecutiveStateCallCount()
{
    return std::pair<int, ExecutionState>(continuously_called_times_, exec_state_);
}

void ScanReplanFsm::PrintFsmExecState()
{
    static std::string state_str[7] = {
        "INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};

    std::cout << "[FSM]: state: " + state_str[int(exec_state_)] << std::endl;
}

void ScanReplanFsm::ExecFsmCallback()
{
    UpdateLocalTrajTimeFreeze();

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
        PrintFsmExecState();
        if (!have_odom_)
            std::cout << "no odom." << std::endl;
        if (!trigger_)
            std::cout << "wait for goal." << std::endl;
        fsm_num = 0;
    }

    switch (exec_state_)
    {
        case INIT:
        {
            if (!have_odom_)
            {
                return;
            }
            if (!trigger_)
            {
                return;
            }
            ChangeFsmExecState(WAIT_TARGET, "FSM");
            break;
        }

        case WAIT_TARGET:
        {
            if (!have_target_)
                return;
            else
            {
                ChangeFsmExecState(GEN_NEW_TRAJ, "FSM");
            }
            break;
        }

        case GEN_NEW_TRAJ:
        {
            if (IsUsingGlobalPath() && HasReachedReferenceGoal())
            {
                CancelReferenceRoute();
                break;
            }
            if (!IsRetryReady())
                break;
            if (IsUsingGlobalPath())
                SetStartStateFromOdometry();
            else
                SetStartStateFromOdomOrCurrentTraj();

            // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
            // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
            // start_yaw_(1) = start_yaw_(2) = 0.0;

            bool flag_random_poly_init;
            if (GetConsecutiveStateCallCount().first == 1)
                flag_random_poly_init = false;
            else
                flag_random_poly_init = true;

            bool success = CallReboundReplan(true, flag_random_poly_init);
            if (success)
            {
                RecordPlanningResult(true);
                ChangeFsmExecState(EXEC_TRAJ, "FSM");
                flag_escape_emergency_ = true;
            }
            else
            {
                RecordPlanningResult(false);
                ChangeFsmExecState(GEN_NEW_TRAJ, "FSM");
            }
            break;
        }

        case REPLAN_TRAJ:
        {
            if (IsUsingGlobalPath() && HasReachedReferenceGoal())
            {
                CancelReferenceRoute();
                break;
            }
            if (!IsRetryReady())
                break;

            if (PlanFromCurrentTraj())
            {
                RecordPlanningResult(true);
                ChangeFsmExecState(EXEC_TRAJ, "FSM");
            }
            else
            {
                RecordPlanningResult(false);
                ChangeFsmExecState(REPLAN_TRAJ, "FSM");
            }

            break;
        }

        case EXEC_TRAJ:
        {
            /* determine if need to replan */
            LocalTrajData* info = &planner_manager_->local_data_;
            rclcpp::Time time_now = node_->now();
            double t_cur = (time_now - info->start_time_).seconds();
            t_cur = std::min(info->duration_, t_cur);

            Eigen::Vector3d pos = info->position_traj_.EvaluateDeBoorT(t_cur);

            if (IsUsingGlobalPath())
            {
                if (HasReachedReferenceGoal())
                {
                    RCLCPP_INFO(
                        node_->get_logger(), "Global route goal reached from measured odometry");
                    CancelReferenceRoute();
                }
                else if (t_cur >= info->duration_ - 1e-2)
                {
                    warm_start_requested_ = false;
                    ChangeFsmExecState(REPLAN_TRAJ, "GLOBAL_ROUTE_EXPIRED");
                }
                else if ((odom_pos_ - info->start_pos_).norm() >= replan_thresh_)
                {
                    warm_start_requested_ = true;
                    ChangeFsmExecState(REPLAN_TRAJ, "GLOBAL_ROUTE_PROGRESS");
                }
                break;
            }

            if (IsWaypointSequenceMode() && current_wp_ + 1 < (int)active_waypoints_.size() &&
                (end_pt_ - odom_pos_).norm() < 0.5)
            {
                current_wp_++;
                if (PlanNextWaypoint())
                {
                    ChangeFsmExecState(GEN_NEW_TRAJ, "FSM");
                    return;
                }
                RecordPlanningResult(false);
                ChangeFsmExecState(GEN_NEW_TRAJ, "FSM");
                return;
            }

            /* && (end_pt_ - pos).norm() < 0.5 */
            if (t_cur > info->duration_ - 1e-2)
            {
                if (reference_goal_active_ && !HasReachedLocalReferenceGoal())
                {
                    ChangeFsmExecState(REPLAN_TRAJ, "REFERENCE_GOAL");
                    break;
                }
                reference_goal_active_ = false;
                if (IsWaypointSequenceMode() && current_wp_ + 1 < (int)active_waypoints_.size())
                {
                    current_wp_++;
                    if (PlanNextWaypoint())
                    {
                        ChangeFsmExecState(GEN_NEW_TRAJ, "FSM");
                        return;
                    }
                    RecordPlanningResult(false);
                    ChangeFsmExecState(GEN_NEW_TRAJ, "FSM");
                    return;
                }

                if (IsWaypointSequenceMode())
                {
                    active_waypoints_.clear();
                    current_wp_ = 0;
                }

                have_target_ = false;

                ChangeFsmExecState(WAIT_TARGET, "FSM");
                return;
            }
            else if ((end_pt_ - pos).norm() < no_replan_thresh_)
            {
                return;
            }
            else if ((info->start_pos_ - pos).norm() < replan_thresh_)
            {
                return;
            }
            else
            {
                ChangeFsmExecState(REPLAN_TRAJ, "FSM");
            }
            break;
        }

        case EMERGENCY_STOP:
        {
            if (flag_escape_emergency_) // Avoiding repeated calls
            {
                CallEmergencyStop(odom_pos_);
            }
            else
            {
                if (enable_fail_safe_ && odom_vel_.norm() < 0.1)
                    ChangeFsmExecState(GEN_NEW_TRAJ, "FSM");
            }

            flag_escape_emergency_ = false;
            break;
        }
    }

    data_disp_.header.stamp = node_->now();
    data_disp_pub_->publish(data_disp_);
}

bool ScanReplanFsm::IsRetryReady() const
{
    return replan_fail_count_ < 3 || std::chrono::steady_clock::now() >= next_retry_;
}

void ScanReplanFsm::RecordPlanningResult(bool success)
{
    if (success)
    {
        replan_fail_count_ = 0;
        next_retry_ = {};
        return;
    }
    // Saturate the counter: it throttles retries and never abandons the goal.
    replan_fail_count_ = std::min(replan_fail_count_ + 1, 3);
    if (replan_fail_count_ >= 3)
        next_retry_ = std::chrono::steady_clock::now() +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(retry_interval_));
}

bool ScanReplanFsm::PlanFromCurrentTraj()
{
    if (IsUsingGlobalPath())
        return ReplanReferenceRoute();

    LocalTrajData* info = &planner_manager_->local_data_;
    rclcpp::Time time_now = node_->now();
    double t_cur = (time_now - info->start_time_).seconds();
    t_cur = std::min(std::max(t_cur, 0.0), info->duration_);

    const bool use_reference_goal = reference_goal_active_;
    if (use_reference_goal)
    {
        SetStartStateFromOdomOrCurrentTraj();
    }
    else
    {
        start_pt_ = odom_pos_;
        start_vel_ = info->velocity_traj_.EvaluateDeBoorT(t_cur);
        start_acc_ = info->acceleration_traj_.EvaluateDeBoorT(t_cur);

        const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
        if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
        {
            start_vel_.setZero();
            start_acc_.setZero();
        }
    }

    if (!use_reference_goal)
    {
        if (!planner_manager_->PlanGlobalTraj(start_pt_, start_vel_, start_acc_, end_pt_,
                Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()))
        {
            RCLCPP_ERROR(node_->get_logger(),
                "[navi_mode=%d] Unable to refresh global trajectory from odom to current target",
                navi_mode_);
            return false;
        }

        if (!AdjustGlobalTargetIfOccupied())
            return false;
    }

    bool success = CallReboundReplan(true, false);
    if (!success)
    {
        success = CallReboundReplan(true, true);
        if (!success)
            return false;
    }

    return true;
}

bool ScanReplanFsm::ReplanReferenceRoute()
{
    SetStartStateFromOdometry();
    const auto previous_alignment = planning_alignment_;
    if (!PrepareLocalTarget())
        return false;

    const double warm_start_time = GetWarmStartTime(previous_alignment);
    warm_start_requested_ = false;
    if (warm_start_time >= 0.0)
    {
        const auto measured_velocity = start_vel_;
        auto& trajectory = planner_manager_->local_data_;
        start_vel_ = trajectory.velocity_traj_.EvaluateDeBoorT(warm_start_time);
        start_acc_ = trajectory.acceleration_traj_.EvaluateDeBoorT(warm_start_time);
        if (OptimizeLocalTrajectory(false, false, warm_start_time))
            return true;
        start_vel_ = measured_velocity;
        start_acc_.setZero();
    }

    // Keep the same target and alignment through retries in this planning cycle.
    return OptimizeLocalTrajectory(true, false) || OptimizeLocalTrajectory(true, true);
}

double ScanReplanFsm::GetWarmStartTime(const MapAlignment& previous_alignment) const
{
    if (!warm_start_requested_ || have_new_target_ || warm_start_max_position_error_m_ <= 0.0)
        return -1.0;

    if (reference_route_transformed_)
    {
        if (!previous_alignment.IsValid())
            return -1.0;
        const Eigen::Vector3d reprojected =
            planning_alignment_.PointToOdom(previous_alignment.PointToMap(start_pt_));
        const Eigen::Matrix3d rotation_change =
            planning_alignment_.Transform().linear().transpose() *
            previous_alignment.Transform().linear();
        constexpr double kMaxAlignmentRotationRad = 0.174533;
        if ((reprojected - start_pt_).norm() > warm_start_max_position_error_m_ ||
            Eigen::AngleAxisd(rotation_change).angle() > kMaxAlignmentRotationRad)
            return -1.0;
    }

    auto& trajectory = planner_manager_->local_data_;
    const double phase = (node_->now() - trajectory.start_time_).seconds();
    if (trajectory.start_time_.nanoseconds() <= 0 || !std::isfinite(phase) ||
        !std::isfinite(trajectory.duration_) || phase < 0.0 || phase >= trajectory.duration_)
        return -1.0;

    const Eigen::Vector3d planned_position = trajectory.position_traj_.EvaluateDeBoorT(phase);
    if (!planned_position.allFinite() ||
        (planned_position - start_pt_).norm() > warm_start_max_position_error_m_)
        return -1.0;
    return phase;
}

void ScanReplanFsm::SetStartStateFromOdometry()
{
    ConsumePendingOdometry();
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    if (estimate_shm_body_velocity_)
    {
        start_vel_.setZero();
        if (shm_body_velocity_ &&
            SteadyClock::now() - shm_velocity_received_at_ <= kMaxShmVelocityAge)
        {
            start_vel_ = *shm_body_velocity_;
            const double speed = start_vel_.norm();
            const double max_start_speed = planner_manager_->pp_.max_vel_;
            if (speed > max_start_speed)
                start_vel_ *= max_start_speed / speed;
        }
    }
    start_acc_.setZero();
}

void ScanReplanFsm::UpdateShmBodyVelocity(const builtin_interfaces::msg::Time& stamp,
    SteadyClock::time_point received_at, std::uint32_t writer_pid)
{
    // SHM carries the body position in odom. Estimate velocity in that same frame
    // for the optimizer's start state without changing the published Odometry twist.
    if (stamp.sec < 0 || stamp.nanosec >= kNanosecondsPerSecond || !odom_pos_.allFinite())
    {
        shm_velocity_stamp_ns_ = 0;
        shm_body_velocity_.reset();
        return;
    }

    const auto stamp_ns =
        static_cast<std::int64_t>(stamp.sec) * kNanosecondsPerSecond + stamp.nanosec;
    const auto interval = std::chrono::nanoseconds(stamp_ns - shm_velocity_stamp_ns_);
    const bool continuous = writer_pid == shm_velocity_writer_pid_ && shm_velocity_stamp_ns_ > 0 &&
        interval.count() > 0 && interval <= kMaxShmVelocityAge &&
        received_at - shm_velocity_received_at_ <= kMaxShmVelocityAge;
    const Eigen::Vector3d displacement = odom_pos_ - shm_velocity_position_;
    const double dt = std::chrono::duration<double>(interval).count();
    const double outlier_speed = std::max(
        kMinShmOutlierSpeedMps, kShmOutlierSpeedLimitFactor * planner_manager_->pp_.max_vel_);
    const bool plausible =
        continuous && displacement.norm() <= std::min(kMaxShmPoseStepM, outlier_speed * dt);
    if (plausible && interval < kMinShmPoseInterval)
        return;

    shm_velocity_writer_pid_ = writer_pid;
    shm_velocity_stamp_ns_ = stamp_ns;
    shm_velocity_position_ = odom_pos_;
    shm_velocity_received_at_ = received_at;
    if (!plausible)
    {
        shm_body_velocity_.reset();
        return;
    }

    const Eigen::Vector3d measured_velocity = displacement / dt;
    if (!shm_body_velocity_)
        shm_body_velocity_ = measured_velocity;
    else
        *shm_body_velocity_ +=
            dt / (kShmVelocityTimeConstantS + dt) * (measured_velocity - *shm_body_velocity_);
}

void ScanReplanFsm::SetStartStateFromOdomOrCurrentTraj()
{
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    LocalTrajData* info = &planner_manager_->local_data_;
    if (info->start_time_.seconds() < 1e-5 || info->duration_ <= 1e-5)
        return;

    const double raw_t_cur = (node_->now() - info->start_time_).seconds();
    if (raw_t_cur < -1e-3 || raw_t_cur > info->duration_ + 0.2)
        return;

    const double t_cur = std::min(std::max(raw_t_cur, 0.0), info->duration_);
    start_vel_ = info->velocity_traj_.EvaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.EvaluateDeBoorT(t_cur);

    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (!IsUsingGlobalPath() && !reference_goal_active_ && to_goal.norm() > 1e-3 &&
        start_vel_.head<2>().dot(to_goal) < 0.0)
    {
        start_vel_.setZero();
        start_acc_.setZero();
    }
}

void ScanReplanFsm::CheckCollisionCallback()
{
    UpdateLocalTrajTimeFreeze();

    LocalTrajData* info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;

    if (exec_state_ == WAIT_TARGET || info->start_time_.seconds() < 1e-5)
        return;

    /* ---------- check trajectory ---------- */
    constexpr double kTimeStepSeconds = 0.01;
    double t_cur = (node_->now() - info->start_time_).seconds();
    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += kTimeStepSeconds)
    {
        if (t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the
                                         // trajectory is considered valid and will get checked.
            break;

        Eigen::Vector3d pos = info->position_traj_.EvaluateDeBoorT(t);
        Eigen::Vector3d pos_next =
            info->position_traj_.EvaluateDeBoorT(std::min(t + kTimeStepSeconds, info->duration_));
        bool occupied = false;
        {
            auto map_lock = map->LockForPlanning();
            occupied = map->GetInflateOccupancy(pos, EstimateYawFromSegment(pos, pos_next)) != 0;
        }
        if (occupied)
        {
            warm_start_requested_ = false;
            const bool attempt = IsRetryReady();
            if (attempt && PlanFromCurrentTraj()) // Make a chance
            {
                RecordPlanningResult(true);
                ChangeFsmExecState(EXEC_TRAJ, "SAFETY");
                return;
            }
            else
            {
                if (attempt)
                    RecordPlanningResult(false);
                if (t - t_cur < emergency_time_)
                {
                    RCLCPP_WARN(node_->get_logger(), "Obstacle discovered; emergency stop in %.3fs",
                        t - t_cur);
                    ChangeFsmExecState(EMERGENCY_STOP, "SAFETY");
                }
                else
                {
                    // ROS_WARN("current traj in collision, replan.");
                    ChangeFsmExecState(REPLAN_TRAJ, "SAFETY");
                }
                return;
            }
            break;
        }
    }
}

bool ScanReplanFsm::CallReboundReplan(bool flag_use_poly_init, bool use_random_polynomial)
{
    return PrepareLocalTarget() &&
        OptimizeLocalTrajectory(flag_use_poly_init, use_random_polynomial);
}

bool ScanReplanFsm::PrepareLocalTarget()
{
    if ((reference_route_transformed_ && IsUsingGlobalPath()) || reference_goal_active_)
    {
        if (!GetCurrentMapAlignment(planning_alignment_))
        {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                "Reference goal retained; waiting for its coordinate transform");
            return false;
        }
    }
    if (reference_goal_active_)
    {
        end_pt_ = planning_alignment_.PointToOdom(reference_goal_);
        const Eigen::Vector2d to_goal = end_pt_.head<2>() - start_pt_.head<2>();
        if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
        {
            start_vel_.setZero();
            start_acc_.setZero();
        }
        if (!planner_manager_->PlanGlobalTraj(start_pt_, start_vel_, start_acc_, end_pt_,
                Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()) ||
            !AdjustGlobalTargetIfOccupied())
            return false;
    }
    if (IsUsingGlobalPath())
    {
        if (!GetReferenceLocalTarget())
            return false;
    }
    else
        GetLocalTarget();
    return true;
}

bool ScanReplanFsm::OptimizeLocalTrajectory(
    bool use_polynomial, bool use_random_seed, double warm_start_time)
{
    bool plan_success = planner_manager_->ReboundReplan(start_pt_, start_vel_, start_acc_,
        local_target_pt_, local_target_vel_, (have_new_target_ || use_polynomial), use_random_seed,
        warm_start_time);
    have_new_target_ = false;

    if (plan_success)
    {
        auto info = &planner_manager_->local_data_;

        /* publish traj */
        scan_planner_msgs::msg::Bspline bspline;
        bspline.order = 3;
        bspline.start_time = info->start_time_;
        bspline.traj_id = info->traj_id_;

        Eigen::MatrixXd pos_pts = info->position_traj_.GetControlPoint();
        bspline.pos_pts.reserve(pos_pts.cols());
        for (int i = 0; i < pos_pts.cols(); ++i)
        {
            geometry_msgs::msg::Point pt;
            pt.x = pos_pts(0, i);
            pt.y = pos_pts(1, i);
            pt.z = pos_pts(2, i);
            bspline.pos_pts.push_back(pt);
        }

        Eigen::VectorXd knots = info->position_traj_.GetKnot();
        bspline.knots.reserve(knots.rows());
        for (int i = 0; i < knots.rows(); ++i)
        {
            bspline.knots.push_back(knots(i));
        }

        bspline_pub_->publish(bspline);
        warm_start_requested_ = false;
        if (IsUsingGlobalPath())
            RCLCPP_INFO(node_->get_logger(),
                "Replan initialization: %s spline=%ld start_speed_mps=%.3f",
                warm_start_time >= 0.0 ? "warm_start" : "measured",
                static_cast<long>(bspline.traj_id), start_vel_.norm());

        visualization_->DisplayOptimalTraj(info->position_traj_, 0);
    }

    return plan_success;
}

bool ScanReplanFsm::CallEmergencyStop(Eigen::Vector3d stop_pos)
{
    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    scan_planner_msgs::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.GetControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
        geometry_msgs::msg::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.GetKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
        bspline.knots.push_back(knots(i));
    }

    bspline_pub_->publish(bspline);

    return true;
}

bool ScanReplanFsm::IsUsingGlobalPath() const
{
    return use_global_path_ &&
        (!allow_local_fallback_ ||
            command_state_.GetMode() != NavigationCommandState::Mode::kLocalGoal);
}

bool ScanReplanFsm::AcceptHybridCommand(
    const builtin_interfaces::msg::Time& stamp, NavigationCommandState::Mode mode)
{
    if (command_state_.Accept(stamp.sec, stamp.nanosec, mode))
        return true;
    RCLCPP_WARN(
        node_->get_logger(), "Ignore hybrid command with missing or non-increasing source stamp");
    return false;
}

void ScanReplanFsm::CancelReferenceRoute()
{
    command_state_.SetMode(NavigationCommandState::Mode::kWaiting);
    reference_route_.Clear();
    reference_route_transformed_ = false;
    reference_goal_active_ = false;
    have_target_ = false;
    have_new_target_ = false;
    trigger_ = false;
    warm_start_requested_ = false;
    RecordPlanningResult(true);
    if (have_odom_)
        CallEmergencyStop(odom_pos_);
    ChangeFsmExecState(have_odom_ ? WAIT_TARGET : INIT, "GLOBAL_ROUTE_CANCEL");
}

bool ScanReplanFsm::GetCurrentMapAlignment(MapAlignment& alignment)
{
    if (reference_frame_ == self_inflation_frame_id_)
    {
        alignment = MapAlignment();
        return true;
    }
    std::lock_guard<std::mutex> lock(alignment_mutex_);
    alignment = latest_alignment_;
    return alignment.IsValid();
}

void ScanReplanFsm::MapAlignmentCallback(
    const geometry_msgs::msg::TransformStamped::ConstSharedPtr& message)
{
    if (!message)
        return;
    const auto& translation = message->transform.translation;
    const auto& rotation = message->transform.rotation;
    std::lock_guard<std::mutex> lock(alignment_mutex_);
    // Cache metadata only: no FSM/route/progress/trajectory/command mutation.
    latest_alignment_.Update(message->header.frame_id, message->child_frame_id, reference_frame_,
        self_inflation_frame_id_, Eigen::Vector3d(translation.x, translation.y, translation.z),
        Eigen::Quaterniond(rotation.w, rotation.x, rotation.y, rotation.z));
}

bool ScanReplanFsm::HasReachedLocalReferenceGoal()
{
    if (!reference_goal_active_ || !have_odom_)
        return false;
    MapAlignment alignment;
    return GetCurrentMapAlignment(alignment) &&
        (alignment.PointToMap(odom_pos_) - reference_goal_).norm() <= global_goal_tolerance_;
}

bool ScanReplanFsm::HasReachedReferenceGoal()
{
    if (reference_route_.IsEmpty() || !have_odom_)
        return false;
    Eigen::Vector3d body = odom_pos_;
    if (reference_route_transformed_)
    {
        MapAlignment alignment;
        if (!GetCurrentMapAlignment(alignment))
            return false;
        body = alignment.PointToMap(body);
    }
    reference_route_.UpdateProgress(body, std::max(1.0, replan_thresh_ * 1.5));
    return reference_route_.GetLength() - reference_route_.GetProgress() <=
        global_goal_tolerance_ &&
        (body - reference_route_.GetPoints().back()).norm() <= global_goal_tolerance_;
}

bool ScanReplanFsm::GetReferenceLocalTarget()
{
    if (reference_route_.IsEmpty() || !have_odom_)
        return false;
    const auto body_plane = MakeBodyPlaneProjection(odom_pos_, odom_orient_);
    if (!body_plane)
    {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
            "Global route retained; waiting for a valid body pose");
        return false;
    }
    auto map = planner_manager_->grid_map_;
    auto map_lock = map->LockForPlanning();
    if (!map->HasDepthObservation() || !map->IsOdometryValid())
    {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
            "Global route retained; waiting for local map observations");
        return false;
    }
    const Eigen::Vector3d reference_body =
        reference_route_transformed_ ? planning_alignment_.PointToMap(odom_pos_) : odom_pos_;
    reference_route_.UpdateProgress(reference_body, std::max(1.0, replan_thresh_ * 1.5));
    const double progress = reference_route_.GetProgress();
    const double desired_end =
        reference_route_.GetLookahead(global_lookahead_distance_, global_goal_tolerance_, false);
    double selected_end = desired_end;
    const double step = std::min(0.1, map->GetResolution());
    Eigen::Vector3d selected_target;
    const auto select_usable_target = [&](double s)
    {
        const Eigen::Vector3d reference_point = reference_route_.GetPosition(s);
        const Eigen::Vector3d odom_point = reference_route_transformed_
            ? planning_alignment_.PointToOdom(reference_point)
            : reference_point;
        const Eigen::Vector3d point = *body_plane * odom_point;
        const bool usable = (point - start_pt_).norm() >= 1e-3 &&
            map->GetInflateOccupancy(point, EstimateYawFromSegment(start_pt_, point)) == 0;
        if (usable)
            selected_target = point;
        return usable;
    };
    // Check possible goals, not the intervening route or its footprint. The
    // ordinary local planner remains responsible for finding a safe trajectory.
    bool found_target = select_usable_target(selected_end);
    for (double s = desired_end - step; !found_target && s >= progress; s -= step)
    {
        if (select_usable_target(s))
        {
            selected_end = s;
            found_target = true;
        }
    }
    if (!found_target)
    {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
            "Global route retained; no usable local goal yet");
        return false;
    }
    local_target_pt_ = selected_target;
    end_pt_ = reference_route_transformed_
        ? planning_alignment_.PointToOdom(reference_route_.GetPoints().back())
        : reference_route_.GetPoints().back();
    const Eigen::Vector3d to_target = local_target_pt_ - start_pt_;
    const Eigen::Vector2d heading = to_target.head<2>();
    if (heading.norm() > 1e-3 && start_vel_.head<2>().dot(heading) < 0.0)
    {
        start_vel_.setZero();
        start_acc_.setZero();
    }
    const Eigen::Vector3d cruise_velocity = to_target.normalized() * planner_manager_->pp_.max_vel_;
    const double remaining = reference_route_.GetLength() - selected_end;
    local_target_vel_ = LocalTargetVelocity(
        cruise_velocity, remaining, planner_manager_->pp_.max_vel_, planner_manager_->pp_.max_acc_);
    const char* reason = remaining < global_goal_tolerance_ ? "near_goal"
        : selected_end < desired_end - 1e-3                 ? "target_adjusted"
                                                            : "normal_arc";
    visualization_->DisplayGoalPoint(
        local_target_pt_, Eigen::Vector4d(1.0, 0.5, 0.0, 1.0), 0.18, 1000);
    RCLCPP_INFO(node_->get_logger(),
        "GLOBAL_WINDOW_JSON {\"progress_s\":%.6f,\"target_s\":%.6f,\"arc_window\":%.6f,"
        "\"target_xyz\":[%.6f,%.6f,%.6f],\"target_velocity_xyz\":[%.6f,%.6f,%.6f],"
        "\"terminal_speed\":%.6f,\"reason\":\"%s\",\"route_length\":%.6f}",
        progress, selected_end, selected_end - progress, local_target_pt_.x(), local_target_pt_.y(),
        local_target_pt_.z(), local_target_vel_.x(), local_target_vel_.y(), local_target_vel_.z(),
        local_target_vel_.norm(), reason, reference_route_.GetLength());
    return true;
}

void ScanReplanFsm::GetLocalTarget()
{
    auto map_lock = planner_manager_->grid_map_->LockForPlanning();
    double t;

    double t_step = planning_horizon_ / 20 / planner_manager_->pp_.max_vel_;
    double dist_min = 9999, dist_min_t = 0.0;
    double target_t = planner_manager_->global_data_.global_duration_;
    for (t = planner_manager_->global_data_.last_progress_time_;
        t < planner_manager_->global_data_.global_duration_; t += t_step)
    {
        Eigen::Vector3d pos_t = planner_manager_->global_data_.GetPosition(t);
        double dist = (pos_t - start_pt_).norm();

        if (t < planner_manager_->global_data_.last_progress_time_ + 1e-5 &&
            dist > planning_horizon_)
        {
            RCLCPP_ERROR(node_->get_logger(),
                "Local target progress mismatch: distance=%.3f horizon=%.3f progress_time=%.3f",
                dist, planning_horizon_, planner_manager_->global_data_.last_progress_time_);
            local_target_pt_ = pos_t;
            target_t = t;
            planner_manager_->global_data_.last_progress_time_ = t;
            break;
        }
        if (dist < dist_min)
        {
            dist_min = dist;
            dist_min_t = t;
        }
        if (dist >= planning_horizon_)
        {
            local_target_pt_ = pos_t;
            target_t = t;
            planner_manager_->global_data_.last_progress_time_ = dist_min_t;
            break;
        }
    }
    if (t > planner_manager_->global_data_.global_duration_) // Last global point
    {
        local_target_pt_ = end_pt_;
        target_t = planner_manager_->global_data_.global_duration_;
    }

    auto target_occupancy = [&](const Eigen::Vector3d& pt)
    {
        return planner_manager_->grid_map_->GetInflateOccupancy(
            pt, EstimateYawFromSegment(odom_pos_, pt));
    };

    if (target_occupancy(local_target_pt_) != 0)
    {
        bool found_free_target = false;
        double adjusted_t = target_t;

        for (double dt = 0.0; dt <= planner_manager_->global_data_.global_duration_; dt += t_step)
        {
            double t_forward = target_t + dt;
            if (t_forward <= planner_manager_->global_data_.global_duration_)
            {
                Eigen::Vector3d pt = planner_manager_->global_data_.GetPosition(t_forward);
                if (target_occupancy(pt) == 0)
                {
                    local_target_pt_ = pt;
                    adjusted_t = t_forward;
                    found_free_target = true;
                    break;
                }
            }

            double t_backward = target_t - dt;
            if (t_backward >= std::max(0.0, dist_min_t))
            {
                Eigen::Vector3d pt = planner_manager_->global_data_.GetPosition(t_backward);
                if (target_occupancy(pt) == 0)
                {
                    local_target_pt_ = pt;
                    adjusted_t = t_backward;
                    found_free_target = true;
                    break;
                }
            }
        }

        if (found_free_target)
        {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                "Local target was adjusted to a nearby collision-free point");
            target_t = adjusted_t;
        }
        else
        {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                "Local target is in collision and no nearby free target was found");
        }
    }

    local_target_vel_ = LocalTargetVelocity(planner_manager_->global_data_.GetVelocity(target_t),
        (end_pt_ - local_target_pt_).norm(), planner_manager_->pp_.max_vel_,
        planner_manager_->pp_.max_acc_);
}
} // namespace scan_planner
