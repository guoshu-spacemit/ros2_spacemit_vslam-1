/**
 * @file closed_loop_controller.cpp
 * @brief Track SCAN trajectories and publish body velocity commands.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Inherit the ROS domain for native DDS by default.
 * Added localization checks for velocity commands on 2026-12-01.
 * This controller uses EGO-Planner's UniformBspline implementation (GPLv3).
 */
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string_view>
#include <vector>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <scan_planner_msgs/msg/bspline.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>

#include "bspline_opt/uniform_bspline.h"
#include "plan_env/navigation_shm.h"
#include "plan_env/ros2_native_dds.h"
#include "plan_manage/velocity_minimum.h"

namespace scan_planner
{
class ClosedLoopController : public rclcpp::Node
{
public:
    ClosedLoopController() : Node("closed_loop_controller")
    {
        time_forward_ = declare_parameter<double>("time_forward", 0.8);
        heading_error_threshold_ = declare_parameter<double>("heading_error_threshold", 0.8);
        kp_pos_ = declare_parameter<double>("kp_pos", 0.8);
        kp_yaw_ = declare_parameter<double>("kp_yaw", 1.5);
        max_vx_ = declare_parameter<double>("max_vx", 0.75);
        max_vy_ = declare_parameter<double>("max_vy", 0.35);
        max_vyaw_ = std::min(declare_parameter<double>("max_vyaw", 1.0), kMaxVYawLimit);
        finish_dist_ = declare_parameter<double>("finish_dist", 0.15);
        min_vx_ = declare_parameter<double>("min_vx", 0.30);
        min_vy_ = declare_parameter<double>("min_vy", 0.0);
        min_vyaw_ = declare_parameter<double>("min_vyaw", 0.10);
        if (!ValidMinimum(min_vx_, max_vx_) || !ValidMinimum(min_vy_, max_vy_) ||
            !ValidMinimum(min_vyaw_, max_vyaw_))
        {
            throw std::invalid_argument(
                "Velocity minima must be finite and between zero and their maxima");
        }
        const auto localization_topic =
            declare_parameter<std::string>("input.localization_status_topic", "");
        use_localization_gate_ = !localization_topic.empty();
        localization_timeout_ = declare_parameter<double>("localization_state_timeout_sec", 0.5);
        odom_timeout_ = declare_parameter<double>("odom_timeout_sec", 0.5);
        if (use_localization_gate_ &&
            (!std::isfinite(localization_timeout_) || localization_timeout_ <= 0.0 ||
                !std::isfinite(odom_timeout_) || odom_timeout_ <= 0.0))
        {
            throw std::invalid_argument(
                "Localization and odometry timeout must be finite and positive");
        }
        if (use_localization_gate_)
        {
            // A late subscriber must wait for a live bridge event instead of a latched old state.
            localization_sub_ = create_subscription<std_msgs::msg::String>(localization_topic,
                rclcpp::QoS(16).reliable().durability_volatile(),
                std::bind(
                    &ClosedLoopController::LocalizationCallback, this, std::placeholders::_1));
        }

        bspline_sub_ = create_subscription<scan_planner_msgs::msg::Bspline>("planning/bspline", 10,
            std::bind(&ClosedLoopController::BsplineCallback, this, std::placeholders::_1));
        const bool use_navigation_shm = declare_parameter<bool>("input.use_navigation_shm", false);
        const std::string navigation_shm_name = declare_parameter<std::string>(
            "input.navigation_shm_name", uav_navigation_shm::kDefaultName);
        const bool use_native_dds = declare_parameter<bool>("input.use_native_dds", false);
        const auto ros_domain = get_node_base_interface()->get_context()->get_domain_id();
        const int dds_domain =
            declare_parameter<int>("input.dds_domain_id", static_cast<int>(ros_domain));
        const std::string dds_body_topic =
            declare_parameter<std::string>("input.dds_body_pose_topic", "/go2/odom");
        const bool shared_memory_only =
            declare_parameter<bool>("input.dds_shared_memory_only", false);
        if (use_navigation_shm)
        {
            navigation_shm_reader_ =
                std::make_unique<uav_navigation_shm::Reader>(navigation_shm_name);
            navigation_shm_timer_ = create_wall_timer(std::chrono::milliseconds(5),
                std::bind(&ClosedLoopController::NavigationShmCallback, this));
        }
        else if (use_native_dds)
        {
            odom_dds_context_ = std::make_shared<plan_env::NativeDdsContext>(
                static_cast<std::uint32_t>(dds_domain), shared_memory_only);
            odom_dds_sub_ =
                std::make_unique<plan_env::NativeDdsSubscriber<nav_msgs::msg::Odometry>>(
                    dds_body_topic,
                    std::bind(&ClosedLoopController::OdomCallback, this, std::placeholders::_1),
                    static_cast<std::uint32_t>(dds_domain), odom_dds_context_);
        }
        else
        {
            odom_sub_ =
                create_subscription<nav_msgs::msg::Odometry>("body_pose", rclcpp::SensorDataQoS(),
                    std::bind(&ClosedLoopController::OdomCallback, this, std::placeholders::_1));
        }
        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 20);
        execution_frozen_pub_ =
            create_publisher<std_msgs::msg::Bool>("planning/go2_execution_frozen", 10);
        cmd_timer_ = create_wall_timer(
            std::chrono::milliseconds(10), std::bind(&ClosedLoopController::CmdCallback, this));
        last_update_time_ = now();
        RCLCPP_INFO(get_logger(), "Closed-loop controller ready: odometry=%s",
            use_navigation_shm ? "POSIX SHM"
                                : (use_native_dds ? (shared_memory_only ? "native DDS SHM-only"
                                                                        : "native DDS SHM+UDP")
                                                : "ROS subscription"));
    }

private:
    using SteadyClock = std::chrono::steady_clock;
    static constexpr double kMaxVYawLimit = 1.0;
    static constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;
    static constexpr double kLinearDeadband = 0.025;
    static constexpr double kAngularDeadband = 0.015;
    static constexpr double kLinearStoppingDeceleration = 0.5;
    static constexpr double kAngularStoppingDeceleration = 1.0;

    static bool ValidMinimum(double minimum, double maximum)
    {
        return std::isfinite(minimum) && std::isfinite(maximum) && minimum >= 0.0 &&
            minimum <= maximum;
    }

    static std::int64_t StampNs(const builtin_interfaces::msg::Time& stamp)
    {
        if (stamp.sec < 0 || stamp.nanosec >= kNanosecondsPerSecond)
            return -1;
        return static_cast<std::int64_t>(stamp.sec) * kNanosecondsPerSecond + stamp.nanosec;
    }

    bool UpdateMotionGate(SteadyClock::time_point received, const rclcpp::Time& ros_time)
    {
        if (!use_localization_gate_)
            return true;
        const char* blocked = nullptr;
        if (!localized_)
            blocked = "waiting for LOCALIZED";
        else if (received - localization_received_ >
            std::chrono::duration<double>(localization_timeout_))
            blocked = "localization state timed out";
        else if (!have_odom_ ||
            received - odom_received_ > std::chrono::duration<double>(odom_timeout_))
            blocked = "waiting for fresh odometry";

        if (blocked)
        {
            gate_open_ = false;
            receive_traj_ = false;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Motion blocked: %s", blocked);
            return false;
        }
        if (!gate_open_)
        {
            gate_open_ = true;
            accept_spline_after_ns_ = ros_time.nanoseconds();
            RCLCPP_INFO(
                get_logger(), "Localization and odometry ready; waiting for a new B-spline");
        }
        return true;
    }

    void LocalizationCallback(const std_msgs::msg::String::ConstSharedPtr& msg)
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        const auto received = SteadyClock::now();
        const auto ros_time = now();
        if (gate_open_)
            UpdateMotionGate(received, ros_time);

        const std::string_view state(msg->data);
        bool localized = state.substr(0, state.find_first_of(": \t\r\n")) == "LOCALIZED";
        if (localized)
        {
            constexpr std::string_view kStampLabel = "timestamp_ns=";
            const auto stamp_at = state.find(kStampLabel);
            if (stamp_at == std::string_view::npos)
            {
                localized = false;
            }
            else
            {
                const auto stamp = state.substr(stamp_at + kStampLabel.size());
                const auto digits = stamp.substr(0, stamp.find_first_of(" \t\r\n"));
                std::int64_t value = 0;
                const auto result =
                    std::from_chars(digits.data(), digits.data() + digits.size(), value);
                if (result.ec != std::errc{} || result.ptr != digits.data() + digits.size() ||
                    value <= 0)
                {
                    localized = false;
                }
                else if (value <= localization_source_stamp_ns_)
                {
                    return;
                }
                else
                {
                    localization_source_stamp_ns_ = value;
                    localization_received_ = received;
                }
            }
        }
        localized_ = localized;
        if (!UpdateMotionGate(received, ros_time))
        {
            PublishExecutionFrozen(false);
            PublishStop();
        }
    }

    static double NormalizeAngle(double angle)
    {
        while (angle > M_PI)
            angle -= 2.0 * M_PI;
        while (angle < -M_PI)
            angle += 2.0 * M_PI;
        return angle;
    }

    static Eigen::Vector2d ClampNorm(const Eigen::Vector2d& value, double max_norm)
    {
        const double norm = value.norm();
        return (norm <= max_norm || norm < 1e-6) ? value : value / norm * max_norm;
    }

    Eigen::Vector2d LimitCombinedVelocity(Eigen::Vector2d velocity) const
    {
        const double max_speed = std::max(max_vx_, max_vy_);
        const double max_speed_squared = max_speed * max_speed;
        if (velocity.squaredNorm() <= max_speed_squared)
            return velocity;

        const Eigen::Vector2d floors(min_vx_, min_vy_);
        const Eigen::Index primary = std::abs(velocity.x()) >= std::abs(velocity.y()) ? 0 : 1;
        const Eigen::Index secondary = 1 - primary;
        if (floors.squaredNorm() > max_speed_squared)
        {
            velocity[secondary] = 0.0;
            return velocity;
        }

        // Reserve enough room for the smaller component's floor, then prioritize the larger.
        auto remaining_speed = [max_speed_squared](double used)
        { return std::sqrt(std::max(0.0, max_speed_squared - used * used)); };
        velocity[primary] =
            std::copysign(std::min(std::abs(velocity[primary]), remaining_speed(floors[secondary])),
                velocity[primary]);
        velocity[secondary] =
            std::copysign(std::min(std::abs(velocity[secondary]),
                                std::max(floors[secondary], remaining_speed(velocity[primary]))),
                velocity[secondary]);
        return velocity;
    }

    Eigen::Vector2d ShapeBodyVelocity(
        const Eigen::Vector2d& demand, const Eigen::Vector2d& end_error, bool brake) const
    {
        const auto speed_limit = [brake](double requested, double remaining, double maximum)
        {
            if (!brake)
                return maximum;
            const double room = requested < 0.0 ? -remaining : remaining;
            return ComputeStoppingSpeedLimit(room, kLinearStoppingDeceleration);
        };
        return LimitCombinedVelocity(
            {ApplyVelocityMinimum(demand.x(), min_vx_, max_vx_, kLinearDeadband,
                speed_limit(demand.x(), end_error.x(), max_vx_)),
                ApplyVelocityMinimum(demand.y(), min_vy_, max_vy_, kLinearDeadband,
                    speed_limit(demand.y(), end_error.y(), max_vy_))});
    }

    double EstimateDesiredYaw(double t_cur, const Eigen::Vector3d& pos_des) const
    {
        const double t_look = std::min(traj_duration_, t_cur + time_forward_);
        Eigen::Vector3d direction = traj_[0].EvaluateDeBoorT(t_look) - pos_des;
        if (direction.head<2>().squaredNorm() < 1e-4)
            direction = traj_[1].EvaluateDeBoorT(t_cur);
        return direction.head<2>().squaredNorm() < 1e-4 ? odom_yaw_
                                                        : std::atan2(direction.y(), direction.x());
    }

    void PublishStop(double yaw_rate = 0.0)
    {
        geometry_msgs::msg::Twist cmd;
        cmd.angular.z = std::clamp(yaw_rate, -max_vyaw_, max_vyaw_);
        cmd_vel_pub_->publish(cmd);
    }

    void PublishExecutionFrozen(bool frozen)
    {
        std_msgs::msg::Bool msg;
        msg.data = frozen;
        execution_frozen_pub_->publish(msg);
    }

    void BsplineCallback(const scan_planner_msgs::msg::Bspline::ConstSharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        const auto stamp_ns = StampNs(msg->start_time);
        if (use_localization_gate_)
        {
            if (!UpdateMotionGate(SteadyClock::now(), now()))
                return;
            if (stamp_ns <= accept_spline_after_ns_ || stamp_ns <= last_spline_stamp_ns_)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Ignoring B-spline from before localization recovery or a duplicate stamp");
                return;
            }
        }
        if (msg->pos_pts.empty() || msg->knots.empty() || msg->order <= 0)
        {
            RCLCPP_WARN(get_logger(), "Ignoring invalid B-spline");
            return;
        }
        Eigen::MatrixXd points(3, msg->pos_pts.size());
        for (size_t i = 0; i < msg->pos_pts.size(); ++i)
            points.col(i) << msg->pos_pts[i].x, msg->pos_pts[i].y, msg->pos_pts[i].z;
        Eigen::VectorXd knots(msg->knots.size());
        for (size_t i = 0; i < msg->knots.size(); ++i)
            knots(i) = msg->knots[i];
        UniformBspline position(points, msg->order, 0.1);
        position.SetKnot(knots);
        traj_ = {position, position.GetDerivative()};
        traj_.push_back(traj_[1].GetDerivative());
        traj_duration_ = traj_[0].GetTimeSum();
        last_spline_stamp_ns_ = stamp_ns;
        exec_time_ = 0.0;
        last_update_time_ = now();
        receive_traj_ = true;
    }

    void OdomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        const auto received = SteadyClock::now();
        const auto& position = msg->pose.pose.position;
        const auto& orientation = msg->pose.pose.orientation;
        const Eigen::Vector3d odom_position(position.x, position.y, position.z);
        if (use_localization_gate_)
        {
            if (gate_open_)
                UpdateMotionGate(received, now());
            const double rotation_norm =
                Eigen::Quaterniond(orientation.w, orientation.x, orientation.y, orientation.z)
                    .norm();
            if (!odom_position.allFinite() || !std::isfinite(rotation_norm) || rotation_norm < 1e-9)
            {
                have_odom_ = false;
                UpdateMotionGate(received, now());
                return;
            }
            const auto stamp_ns = StampNs(msg->header.stamp);
            if (stamp_ns < 0 || (stamp_ns > 0 && stamp_ns <= odom_source_stamp_ns_))
                return;
            if (stamp_ns > 0)
                odom_source_stamp_ns_ = stamp_ns;
            odom_received_ = received;
        }
        odom_pos_ = odom_position;
        odom_yaw_ = tf2::getYaw(orientation);
        have_odom_ = true;
        if (use_localization_gate_)
            UpdateMotionGate(received, now());
    }

    void NavigationShmCallback()
    {
        uav_navigation_shm::PoseRecord record;
        if (!navigation_shm_reader_ ||
            !navigation_shm_reader_->ReadBody(navigation_shm_body_sequence_, record))
            return;
        auto message = std::make_shared<nav_msgs::msg::Odometry>();
        if (use_localization_gate_ && record.stamp_ns > 0)
            message->header.stamp = rclcpp::Time(record.stamp_ns);
        message->pose.pose.position.x = record.position[0];
        message->pose.pose.position.y = record.position[1];
        message->pose.pose.position.z = record.position[2];
        message->pose.pose.orientation.x = record.orientation_xyzw[0];
        message->pose.pose.orientation.y = record.orientation_xyzw[1];
        message->pose.pose.orientation.z = record.orientation_xyzw[2];
        message->pose.pose.orientation.w = record.orientation_xyzw[3];
        OdomCallback(message);
    }

    void CmdCallback()
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        const auto current_time = now();
        if (!UpdateMotionGate(SteadyClock::now(), current_time) || !receive_traj_ || !have_odom_)
        {
            PublishExecutionFrozen(false);
            PublishStop();
            return;
        }
        double dt = (current_time - last_update_time_).seconds();
        if (dt < 0.0 || dt > 0.2)
            dt = 0.0;
        const double t_eval = std::min(exec_time_, traj_duration_);
        Eigen::Vector3d pos_des = traj_[0].EvaluateDeBoorT(t_eval);
        const Eigen::Vector2d end_error =
            (traj_[0].EvaluateDeBoorT(traj_duration_) - odom_pos_).head<2>();
        if (t_eval >= traj_duration_ && end_error.norm() < finish_dist_)
        {
            PublishExecutionFrozen(false);
            PublishStop();
            last_update_time_ = current_time;
            return;
        }
        const double yaw_error = NormalizeAngle(EstimateDesiredYaw(t_eval, pos_des) - odom_yaw_);
        const double yaw_command =
            ApplyVelocityMinimum(kp_yaw_ * yaw_error, min_vyaw_, max_vyaw_, kAngularDeadband,
                ComputeStoppingSpeedLimit(std::abs(yaw_error), kAngularStoppingDeceleration));
        if (std::abs(yaw_error) > heading_error_threshold_)
        {
            PublishExecutionFrozen(true);
            PublishStop(yaw_command);
            last_update_time_ = current_time;
            return;
        }

        PublishExecutionFrozen(false);
        exec_time_ = std::min(traj_duration_, exec_time_ + dt);
        last_update_time_ = current_time;
        pos_des = traj_[0].EvaluateDeBoorT(exec_time_);
        const bool elapsed = exec_time_ >= traj_duration_;
        Eigen::Vector3d vel_des = Eigen::Vector3d::Zero();
        if (!elapsed)
            vel_des = traj_[1].EvaluateDeBoorT(exec_time_);
        const Eigen::Vector2d pos_error(pos_des.x() - odom_pos_.x(), pos_des.y() - odom_pos_.y());
        const Eigen::Vector2d vel_world =
            ClampNorm(Eigen::Vector2d(vel_des.x(), vel_des.y()) + kp_pos_ * pos_error,
                std::max(max_vx_, max_vy_));
        const Eigen::Rotation2Dd body_from_odom(-odom_yaw_);
        const bool stop_at_end =
            traj_[1].EvaluateDeBoorT(traj_duration_).head<2>().norm() < kLinearDeadband;
        const double max_speed = std::max(max_vx_, max_vy_);
        const double brake_time = max_speed / kLinearStoppingDeceleration;
        const double stopping_distance = 0.5 * max_speed * brake_time;
        const bool brake = elapsed ||
            (stop_at_end && traj_duration_ - exec_time_ <= brake_time &&
                end_error.norm() <= stopping_distance + finish_dist_);
        const Eigen::Vector2d velocity =
            ShapeBodyVelocity(body_from_odom * vel_world, body_from_odom * end_error, brake);
        geometry_msgs::msg::Twist command;
        command.linear.x = velocity.x();
        command.linear.y = velocity.y();
        command.angular.z = yaw_command;
        if (elapsed && end_error.norm() < finish_dist_)
            command = geometry_msgs::msg::Twist();
        cmd_vel_pub_->publish(command);
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr execution_frozen_pub_;
    rclcpp::Subscription<scan_planner_msgs::msg::Bspline>::SharedPtr bspline_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr localization_sub_;
    std::shared_ptr<plan_env::NativeDdsContext> odom_dds_context_;
    std::unique_ptr<plan_env::NativeDdsSubscriber<nav_msgs::msg::Odometry>> odom_dds_sub_;
    std::unique_ptr<uav_navigation_shm::Reader> navigation_shm_reader_;
    std::uint64_t navigation_shm_body_sequence_{0U};
    rclcpp::TimerBase::SharedPtr navigation_shm_timer_;
    rclcpp::TimerBase::SharedPtr cmd_timer_;
    bool receive_traj_{false};
    bool have_odom_{false};
    bool use_localization_gate_{false};
    bool localized_{false};
    bool gate_open_{false};
    double localization_timeout_, odom_timeout_;
    SteadyClock::time_point localization_received_{}, odom_received_{};
    std::int64_t localization_source_stamp_ns_{0}, odom_source_stamp_ns_{0};
    std::int64_t accept_spline_after_ns_{0}, last_spline_stamp_ns_{0};
    std::vector<UniformBspline> traj_;
    double traj_duration_{0.0};
    Eigen::Vector3d odom_pos_{Eigen::Vector3d::Zero()};
    double odom_yaw_{0.0};
    double exec_time_{0.0};
    rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
    double time_forward_, heading_error_threshold_, kp_pos_, kp_yaw_;
    double max_vx_, max_vy_, max_vyaw_, finish_dist_;
    double min_vx_, min_vy_, min_vyaw_;
    std::mutex odom_mutex_;
};
} // namespace scan_planner

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<scan_planner::ClosedLoopController>());
    rclcpp::shutdown();
    return 0;
}
