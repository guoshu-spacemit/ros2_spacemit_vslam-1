/**
 * @file planner_manager.cpp
 * @brief Build and validate local trajectories and their reference paths.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Corrected the modification date.
 * Updated replanning to preserve trajectory continuity on 2026-12-01.
 * Includes code from EGO-Planner (GPLv3).
 */
#include <algorithm>
#include <cmath>
#include <plan_manage/planner_manager.h>
#include <chrono>
#include <limits>
#include <mutex>
#include <thread>

namespace scan_planner
{
namespace
{
class PeriodicPlanTiming
{
public:
    using Clock = std::chrono::steady_clock;

    explicit PeriodicPlanTiming(rclcpp::Logger logger)
        : logger_(std::move(logger)), start_(Clock::now())
    {
    }

    ~PeriodicPlanTiming()
    {
        const double elapsed_ms =
            std::chrono::duration<double, std::milli>(Clock::now() - start_).count();
        std::lock_guard<std::mutex> lock(stats_mutex_);
        ++count_;
        total_ms_ += elapsed_ms;
        min_ms_ = std::min(min_ms_, elapsed_ms);
        max_ms_ = std::max(max_ms_, elapsed_ms);

        const auto now = Clock::now();
        if (now - interval_start_ < std::chrono::seconds(5))
            return;

        RCLCPP_INFO(logger_, "[PlanStats] plans=%lu avg=%.3f ms min=%.3f ms peak=%.3f ms",
            static_cast<unsigned long>(count_), total_ms_ / count_, min_ms_, max_ms_);
        interval_start_ = now;
        count_ = 0;
        total_ms_ = 0.0;
        min_ms_ = std::numeric_limits<double>::max();
        max_ms_ = 0.0;
    }

private:
    rclcpp::Logger logger_;
    Clock::time_point start_;
    static std::mutex stats_mutex_;
    static Clock::time_point interval_start_;
    static uint64_t count_;
    static double total_ms_;
    static double min_ms_;
    static double max_ms_;
};

std::mutex PeriodicPlanTiming::stats_mutex_;
PeriodicPlanTiming::Clock::time_point PeriodicPlanTiming::interval_start_ =
    PeriodicPlanTiming::Clock::now();
uint64_t PeriodicPlanTiming::count_ = 0;
double PeriodicPlanTiming::total_ms_ = 0.0;
double PeriodicPlanTiming::min_ms_ = std::numeric_limits<double>::max();
double PeriodicPlanTiming::max_ms_ = 0.0;

void ApplyLinearZReference(
    std::vector<Eigen::Vector3d>& points, const double start_z, const double target_z)
{
    if (points.empty())
        return;

    if (points.size() == 1)
    {
        points.front()(2) = start_z;
        return;
    }

    std::vector<double> accumulated_xy_length(points.size(), 0.0);
    for (size_t i = 1; i < points.size(); ++i)
    {
        accumulated_xy_length[i] =
            accumulated_xy_length[i - 1] + (points[i].head<2>() - points[i - 1].head<2>()).norm();
    }

    const double total_xy_length = accumulated_xy_length.back();
    for (size_t i = 0; i < points.size(); ++i)
    {
        const double ratio = total_xy_length > 1e-6
            ? accumulated_xy_length[i] / total_xy_length
            : static_cast<double>(i) / static_cast<double>(points.size() - 1);
        points[i](2) = start_z + ratio * (target_z - start_z);
    }

    points.front()(2) = start_z;
    points.back()(2) = target_z;
}

constexpr double kMinSeedSpacingM = 1e-4;
constexpr size_t kMinSeedIntervals = 6;
constexpr size_t kMaxWarmSeedSamples = 256;

bool BuildWarmStartPoints(const LocalTrajData& old_trajectory, const PlanParameters& parameters,
    const Eigen::Vector3d& start, const Eigen::Vector3d& target,
    const Eigen::Vector3d& target_velocity, double old_time, double interval,
    std::vector<Eigen::Vector3d>& points)
{
    if (old_trajectory.traj_id_ <= 0 || !std::isfinite(old_trajectory.duration_) ||
        !std::isfinite(old_time) || old_time < 0.0 ||
        old_trajectory.duration_ - old_time < interval || !std::isfinite(interval) ||
        interval <= 0.0 || !std::isfinite(parameters.ctrl_pt_dist) ||
        parameters.ctrl_pt_dist <= 0.0 || !std::isfinite(parameters.max_vel_) ||
        parameters.max_vel_ <= 0.0 || !std::isfinite(parameters.planning_horizon_) ||
        parameters.planning_horizon_ <= 0.0 || !start.allFinite() || !target.allFinite() ||
        !target_velocity.allFinite())
        return false;

    const double remaining_time = old_trajectory.duration_ - old_time;
    const Eigen::Vector3d old_start = old_trajectory.position_traj_.EvaluateDeBoorT(old_time);
    if (!old_start.allFinite())
        return false;

    std::vector<Eigen::Vector3d> samples{start};
    std::vector<double> arc{0.0};
    const auto append_sample = [&](const Eigen::Vector3d& sample)
    {
        const double distance = (sample - samples.back()).norm();
        if (!std::isfinite(arc.back() + distance))
            return false;
        if (distance <= kMinSeedSpacingM)
            return true;
        if (samples.size() == kMaxWarmSeedSamples)
            return false;
        samples.push_back(sample);
        arc.push_back(arc.back() + distance);
        return true;
    };

    // Fade the measured start correction to zero with zero endpoint derivatives.
    const Eigen::Vector3d start_offset = start - old_start;
    const double blend_duration = std::min(remaining_time, 2.0 * interval);
    const double tail_samples = std::ceil(remaining_time / interval);
    if (tail_samples >= kMaxWarmSeedSamples)
        return false;
    for (size_t i = 1; i <= static_cast<size_t>(tail_samples); ++i)
    {
        const double elapsed = std::min(i * interval, remaining_time);
        const double ratio = std::min(elapsed / blend_duration, 1.0);
        const double blend = ratio * ratio * ratio * (10.0 + ratio * (-15.0 + 6.0 * ratio));
        const Eigen::Vector3d point =
            old_trajectory.position_traj_.EvaluateDeBoorT(old_time + elapsed);
        if (!append_sample(point + (1.0 - blend) * start_offset))
            return false;
    }

    if (samples.size() < 2 || arc.back() < parameters.ctrl_pt_dist * 0.5)
        return false;
    const Eigen::Vector3d tail_position =
        old_trajectory.position_traj_.EvaluateDeBoorT(old_trajectory.duration_);
    const Eigen::Vector3d tail_velocity =
        old_trajectory.velocity_traj_.EvaluateDeBoorT(old_trajectory.duration_);
    const Eigen::Vector3d tail_acceleration =
        old_trajectory.acceleration_traj_.EvaluateDeBoorT(old_trajectory.duration_);
    if (!tail_position.allFinite() || !tail_velocity.allFinite() || !tail_acceleration.allFinite())
        return false;

    const Eigen::Vector3d extension = target - tail_position;
    const double extension_distance = extension.norm();
    if (extension_distance <= 0.25 * parameters.ctrl_pt_dist)
    {
        // A fixed goal can move a few centimeters on refit. Replace that endpoint in place.
        samples.pop_back();
        arc.pop_back();
    }
    else
    {
        Eigen::Vector2d tail_heading = tail_velocity.head<2>();
        if (tail_heading.norm() <= kMinSeedSpacingM)
            tail_heading = (samples.back() - samples[samples.size() - 2]).head<2>();
        // A shortened or displaced target behind the old tail needs fresh initialization.
        if (tail_heading.dot(extension.head<2>()) < -kMinSeedSpacingM * tail_heading.norm())
            return false;

        const double extension_time = 2.0 * extension_distance / parameters.max_vel_;
        const double extension_samples = std::ceil(extension_time / interval);
        if (extension_samples >= kMaxWarmSeedSamples)
            return false;
        if (extension_time > interval)
        {
            auto continuation = PolynomialTraj::GenerateSingleSegmentTrajectory(tail_position,
                tail_velocity, tail_acceleration, target, target_velocity, Eigen::Vector3d::Zero(),
                extension_time);
            for (size_t i = 1; i < static_cast<size_t>(extension_samples); ++i)
            {
                if (!append_sample(continuation.Evaluate(i * interval)))
                    return false;
            }
        }
    }
    if (!append_sample(target) || samples.size() < 2)
        return false;

    // Bound resampling and keep both endpoints in the uniform fit.
    const double interval_count =
        std::max<double>(kMinSeedIntervals, std::ceil(arc.back() / parameters.ctrl_pt_dist));
    const double max_intervals = std::min<double>(
        kMaxWarmSeedSamples, 3.0 * parameters.planning_horizon_ / parameters.ctrl_pt_dist);
    if (!std::isfinite(max_intervals) || interval_count > max_intervals)
        return false;
    const size_t count = static_cast<size_t>(interval_count);
    points.reserve(count + 1);
    points.push_back(start);
    size_t sample_index = 1;
    for (size_t i = 1; i < count; ++i)
    {
        const double distance = arc.back() * i / count;
        while (sample_index + 1 < arc.size() && arc[sample_index] < distance)
            ++sample_index;
        const double fraction =
            (distance - arc[sample_index - 1]) / (arc[sample_index] - arc[sample_index - 1]);
        points.push_back(samples[sample_index - 1] +
            fraction * (samples[sample_index] - samples[sample_index - 1]));
    }
    points.push_back(target);
    return true;
}

void AnchorSplineStart(Eigen::MatrixXd& control_points, double interval,
    const Eigen::Vector3d& position, const Eigen::Vector3d& velocity,
    const Eigen::Vector3d& acceleration)
{
    // For a uniform cubic, these three points impose the exact initial position and derivatives.
    const Eigen::Vector3d acceleration_offset = interval * interval * acceleration / 6.0;
    control_points.col(0) = position - interval * velocity + 2.0 * acceleration_offset;
    control_points.col(1) = position - acceleration_offset;
    control_points.col(2) = position + interval * velocity + 2.0 * acceleration_offset;
}

bool IsWarmStartSplineClear(GridMap& map, UniformBspline& trajectory, double speed_limit)
{
    constexpr double kMaxCollisionStepS = 0.025;
    constexpr size_t kMaxCollisionSamples = 4096;
    const double duration = trajectory.GetTimeSum();
    const double resolution = map.GetResolution();
    if (!std::isfinite(duration) || duration <= 0.0 || !std::isfinite(resolution) ||
        resolution <= 0.0 || !std::isfinite(speed_limit) || speed_limit <= 0.0)
        return false;
    const double step = std::min(kMaxCollisionStepS, 0.5 * resolution / speed_limit);
    const double sample_count = std::ceil(duration / step);
    if (sample_count > kMaxCollisionSamples)
        return false;

    // Recheck even the inherited tail at publication, including after reparameterizing time.
    const size_t intervals = static_cast<size_t>(sample_count);
    const UniformBspline velocity = trajectory.GetDerivative();
    double yaw = 0.0;
    for (size_t i = 0; i <= intervals; ++i)
    {
        const double t = duration * i / intervals;
        const Eigen::Vector3d position = trajectory.EvaluateDeBoorT(t);
        Eigen::Vector2d heading = velocity.EvaluateDeBoorT(t).head<2>();
        if (i == 0 && heading.norm() <= kMinSeedSpacingM)
            heading = (trajectory.EvaluateDeBoorT(std::min(step, duration)) - position).head<2>();
        if (!position.allFinite() || !heading.allFinite())
            return false;
        if (heading.norm() > kMinSeedSpacingM)
            yaw = std::atan2(heading.y(), heading.x());
        if (map.GetInflateOccupancy(position, yaw) != 0)
            return false;
    }
    return true;
}
} // namespace

// SECTION interfaces for setup and query

ScanPlannerManager::ScanPlannerManager() {}

ScanPlannerManager::~ScanPlannerManager()
{
    std::cout << "des manager" << std::endl;
}

void ScanPlannerManager::InitPlanModules(rclcpp::Node* node, PlanningVisualization::Ptr vis)
{
    node_ = node;
    /* read algorithm parameters */
    const auto get_double = [node](const std::string& name, double default_value)
    {
        if (!node->has_parameter(name))
            node->declare_parameter<double>(name, default_value);
        return node->get_parameter(name).as_double();
    };
    pp_.max_vel_ = get_double("manager.max_vel", -1.0);
    pp_.max_acc_ = get_double("manager.max_acc", -1.0);
    pp_.max_jerk_ = get_double("manager.max_jerk", -1.0);
    pp_.vel_tolerance_ = get_double("optimization.vel_tolerance", 1.0);
    pp_.acc_tolerance_ = get_double("optimization.acc_tolerance", 1.0);
    pp_.feasibility_tolerance_ = get_double("manager.feasibility_tolerance", 0.0);
    pp_.ctrl_pt_dist = get_double("manager.control_points_distance", -1.0);
    pp_.planning_horizon_ = get_double("manager.planning_horizon", 5.0);

    local_data_.traj_id_ = 0;
    grid_map_.reset(new GridMap);
    grid_map_->InitMap(node_);

    bspline_optimizer_rebound_.reset(new BsplineOptimizer);
    bspline_optimizer_rebound_->SetParam(node_);
    bspline_optimizer_rebound_->SetEnvironment(grid_map_);
    bspline_optimizer_rebound_->a_star_.reset(new AStar);
    bspline_optimizer_rebound_->a_star_->InitGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));

    visualization_ = vis;
}

// !SECTION

// SECTION rebond replanning

bool ScanPlannerManager::ReboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
    Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt, Eigen::Vector3d local_target_vel,
    bool use_polynomial_init, bool use_random_polynomial, double warm_start_time)
{
    PeriodicPlanTiming plan_timing(node_->get_logger());
    auto map_lock = grid_map_->LockForPlanning();

    if ((start_pt - local_target_pt).norm() < 1e-3)
    {
        std::cout << "Close to goal" << std::endl;
        continuous_failures_count_++;
        return false;
    }

    /*** STEP 1: INIT ***/
    double ts = (start_pt - local_target_pt).norm() > 0.1
        ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.2
        : pp_.ctrl_pt_dist / pp_.max_vel_ * 5; // pp_.ctrl_pt_dist / pp_.max_vel_ is too tense,
                                               // and will surely exceed the acc/vel limits
    std::vector<Eigen::Vector3d> point_set, start_end_derivatives;
    const bool warm_start = !use_polynomial_init;
    if (warm_start)
    {
        if (!start_vel.allFinite() || !start_acc.allFinite() ||
            !BuildWarmStartPoints(local_data_, pp_, start_pt, local_target_pt, local_target_vel,
                warm_start_time, ts, point_set))
            return false;
        start_end_derivatives = {start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero()};
    }
    else
    {
        PolynomialTraj gl_traj;

        double dist = (start_pt - local_target_pt).norm();
        double time = pow(pp_.max_vel_, 2) / pp_.max_acc_ > dist
            ? sqrt(dist / pp_.max_acc_)
            : (dist - pow(pp_.max_vel_, 2) / pp_.max_acc_) / pp_.max_vel_ +
                2 * pp_.max_vel_ / pp_.max_acc_;

        if (!use_random_polynomial)
        {
            gl_traj = PolynomialTraj::GenerateSingleSegmentTrajectory(start_pt, start_vel,
                start_acc, local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), time);
        }
        else
        {
            Eigen::Vector3d horizon_dir =
                ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
            Eigen::Vector3d vertical_dir =
                ((start_pt - local_target_pt).cross(horizon_dir)).normalized();
            Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
                (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() *
                    horizon_dir * 0.8 * (-0.978 / (continuous_failures_count_ + 0.989) + 0.989) +
                (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() *
                    vertical_dir * 0.4 * (-0.978 / (continuous_failures_count_ + 0.989) + 0.989);
            Eigen::MatrixXd pos(3, 3);
            pos.col(0) = start_pt;
            pos.col(1) = random_inserted_pt;
            pos.col(2) = local_target_pt;
            Eigen::VectorXd t(2);
            t(0) = t(1) = time / 2;
            gl_traj = PolynomialTraj::GenerateMinSnapTrajectory(
                pos, start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero(), t);
        }

        double t;
        bool flag_too_far;
        ts *= 1.5; // ts will be divided by 1.5 in the next
        do
        {
            ts /= 1.5;
            point_set.clear();
            flag_too_far = false;
            Eigen::Vector3d last_pt = gl_traj.Evaluate(0);
            for (t = 0; t < time; t += ts)
            {
                Eigen::Vector3d pt = gl_traj.Evaluate(t);
                if ((last_pt - pt).norm() > pp_.ctrl_pt_dist * 1.5)
                {
                    flag_too_far = true;
                    break;
                }
                last_pt = pt;
                point_set.push_back(pt);
            }
        } while (flag_too_far ||
            point_set.size() < 7); // To make sure the initial path has enough points.
        t -= ts;
        start_end_derivatives.push_back(gl_traj.EvaluateVel(0));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(gl_traj.EvaluateAcc(0));
        start_end_derivatives.push_back(gl_traj.EvaluateAcc(t));
    }

    ApplyLinearZReference(point_set, start_pt(2), local_target_pt(2));

    Eigen::MatrixXd ctrl_pts;
    UniformBspline::ParameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);
    if (warm_start)
        AnchorSplineStart(ctrl_pts, ts, start_pt, start_vel, start_acc);

    std::vector<std::vector<Eigen::Vector3d>> a_star_paths;
    a_star_paths = bspline_optimizer_rebound_->InitControlPoints(ctrl_pts, true);

    static int vis_id = 0;
    visualization_->DisplayInitPathList(point_set, 0.2, 0);
    visualization_->DisplayAStarList(a_star_paths, vis_id);

    /*** STEP 2: OPTIMIZE ***/
    bool flag_step_1_success = bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
    if (!flag_step_1_success)
    {
        continuous_failures_count_++;
        return false;
    }

    /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
    UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
    pos.SetPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

    double ratio;
    bool flag_step_2_success = true;
    if (!pos.CheckFeasibility(ratio, false))
    {
        std::cout << "Need to reallocate time." << std::endl;

        Eigen::MatrixXd optimal_control_points;
        flag_step_2_success = RefineTrajAlgo(
            pos, start_end_derivatives, ratio, ts, optimal_control_points, warm_start);
        if (flag_step_2_success)
            pos = UniformBspline(optimal_control_points, 3, ts);
    }

    if (!flag_step_2_success || !CheckDynamicFeasibility(pos))
    {
        printf("\033[34mThis refined trajectory is unsafe or dynamically infeasible. Skip "
                "publishing it.\n\033[0m");
        continuous_failures_count_++;
        return false;
    }
    if (warm_start && !IsWarmStartSplineClear(*grid_map_, pos, pp_.max_vel_ + pp_.vel_tolerance_))
    {
        ++continuous_failures_count_;
        return false;
    }

    // save planned results
    UpdateTrajInfo(pos, node_->now());

    continuous_failures_count_ = 0;
    return true;
}

bool ScanPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
{
    auto map_lock = grid_map_->LockForPlanning();
    Eigen::MatrixXd control_points(3, 6);
    for (int i = 0; i < 6; i++)
    {
        control_points.col(i) = stop_pos;
    }

    UpdateTrajInfo(UniformBspline(control_points, 3, 1.0), node_->now());

    return true;
}

bool ScanPlannerManager::PlanGlobalTrajWaypoints(const Eigen::Vector3d& start_pos,
    const Eigen::Vector3d& start_vel, const Eigen::Vector3d& start_acc,
    const std::vector<Eigen::Vector3d>& waypoints, const Eigen::Vector3d& end_vel,
    const Eigen::Vector3d& end_acc)
{
    auto map_lock = grid_map_->LockForPlanning();

    // generate global reference trajectory

    if (waypoints.empty())
        return false;

    std::vector<Eigen::Vector3d> points;
    points.push_back(start_pos);

    for (size_t wp_i = 0; wp_i < waypoints.size(); wp_i++)
    {
        points.push_back(waypoints[wp_i]);
    }

    double total_len = 0;
    for (size_t i = 0; i < points.size() - 1; i++)
    {
        total_len += (points[i + 1] - points[i]).norm();
    }

    // insert intermediate points if too far
    std::vector<Eigen::Vector3d> inter_points;
    double dist_thresh = std::max(total_len / 8, 4.0);

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
        inter_points.push_back(points.at(i));
        double dist = (points.at(i + 1) - points.at(i)).norm();

        if (dist > dist_thresh)
        {
            int id_num = floor(dist / dist_thresh) + 1;

            for (int j = 1; j < id_num; ++j)
            {
                Eigen::Vector3d inter_pt = points.at(i) * (1.0 - double(j) / id_num) +
                    points.at(i + 1) * double(j) / id_num;
                inter_points.push_back(inter_pt);
            }
        }
    }

    inter_points.push_back(points.back());

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
        pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
        time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
        gl_traj = PolynomialTraj::GenerateMinSnapTrajectory(
            pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
        gl_traj = PolynomialTraj::GenerateSingleSegmentTrajectory(
            start_pos, start_vel, start_acc, pos.col(1), end_vel, end_acc, time(0));
    else
        return false;

    auto time_now = node_->now();
    global_data_.SetGlobalTraj(gl_traj, time_now);

    return true;
}

bool ScanPlannerManager::PlanGlobalTraj(const Eigen::Vector3d& start_pos,
    const Eigen::Vector3d& start_vel, const Eigen::Vector3d& start_acc,
    const Eigen::Vector3d& end_pos, const Eigen::Vector3d& end_vel, const Eigen::Vector3d& end_acc)
{
    auto map_lock = grid_map_->LockForPlanning();

    // generate global reference trajectory

    std::vector<Eigen::Vector3d> points;
    points.push_back(start_pos);
    points.push_back(end_pos);

    // insert intermediate points if too far
    std::vector<Eigen::Vector3d> inter_points;
    const double dist_thresh = 4.0;

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
        inter_points.push_back(points.at(i));
        double dist = (points.at(i + 1) - points.at(i)).norm();

        if (dist > dist_thresh)
        {
            int id_num = floor(dist / dist_thresh) + 1;

            for (int j = 1; j < id_num; ++j)
            {
                Eigen::Vector3d inter_pt = points.at(i) * (1.0 - double(j) / id_num) +
                    points.at(i + 1) * double(j) / id_num;
                inter_points.push_back(inter_pt);
            }
        }
    }

    inter_points.push_back(points.back());

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
        pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
        time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
        gl_traj = PolynomialTraj::GenerateMinSnapTrajectory(
            pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
        gl_traj = PolynomialTraj::GenerateSingleSegmentTrajectory(
            start_pos, start_vel, start_acc, end_pos, end_vel, end_acc, time(0));
    else
        return false;

    auto time_now = node_->now();
    global_data_.SetGlobalTraj(gl_traj, time_now);

    return true;
}

bool ScanPlannerManager::RefineTrajAlgo(UniformBspline& traj,
    std::vector<Eigen::Vector3d>& start_end_derivative, double ratio, double& ts,
    Eigen::MatrixXd& optimal_control_points, bool anchor_start)
{
    double t_inc;

    Eigen::MatrixXd ctrl_pts;
    const Eigen::Vector3d start = traj.EvaluateDeBoorT(0.0);
    ReparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);
    if (anchor_start)
        AnchorSplineStart(ctrl_pts, ts, start, start_end_derivative[0], start_end_derivative[2]);

    traj = UniformBspline(ctrl_pts, 3, ts);

    double t_step = traj.GetTimeSum() / (ctrl_pts.cols() - 3);
    bspline_optimizer_rebound_->ref_pts_.clear();
    for (double t = 0; t < traj.GetTimeSum() + 1e-4; t += t_step)
        bspline_optimizer_rebound_->ref_pts_.push_back(traj.EvaluateDeBoorT(t));

    bool success =
        bspline_optimizer_rebound_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

    return success;
}

void ScanPlannerManager::UpdateTrajInfo(
    const UniformBspline& position_traj, const rclcpp::Time time_now)
{
    local_data_.start_time_ = time_now;
    local_data_.position_traj_ = position_traj;
    local_data_.velocity_traj_ = local_data_.position_traj_.GetDerivative();
    local_data_.acceleration_traj_ = local_data_.velocity_traj_.GetDerivative();
    local_data_.start_pos_ = local_data_.position_traj_.EvaluateDeBoorT(0.0);
    local_data_.duration_ = local_data_.position_traj_.GetTimeSum();
    local_data_.traj_id_ += 1;
}

bool ScanPlannerManager::CheckDynamicFeasibility(UniformBspline position_traj)
{
    UniformBspline vel_traj = position_traj.GetDerivative();
    UniformBspline acc_traj = vel_traj.GetDerivative();
    const double duration = position_traj.GetTimeSum();
    const double sample_dt = std::max(0.01, std::min(0.05, duration / 50.0));
    const double vel_limit = pp_.max_vel_ + pp_.vel_tolerance_;
    const double acc_limit = pp_.max_acc_ + pp_.acc_tolerance_;

    for (double t = 0.0; t < duration + 1e-6; t += sample_dt)
    {
        const double tc = std::min(t, duration);
        Eigen::Vector3d vel = vel_traj.EvaluateDeBoorT(tc);
        if (vel.norm() > vel_limit)
        {
            RCLCPP_WARN(node_->get_logger(),
                "Dynamic feasibility failed: velocity at t=%.3f is %.3f > %.3f", tc, vel.norm(),
                vel_limit);
            return false;
        }

        Eigen::Vector3d acc = acc_traj.EvaluateDeBoorT(tc);
        if (acc.norm() > acc_limit)
        {
            RCLCPP_WARN(node_->get_logger(),
                "Dynamic feasibility failed: acceleration at t=%.3f is %.3f > %.3f", tc, acc.norm(),
                acc_limit);
            return false;
        }
    }

    return true;
}

void ScanPlannerManager::ReparamBspline(UniformBspline& bspline,
    std::vector<Eigen::Vector3d>& start_end_derivative, double ratio, Eigen::MatrixXd& ctrl_pts,
    double& dt, double& time_inc)
{
    double time_origin = bspline.GetTimeSum();
    int seg_num = bspline.GetControlPoint().cols() - 3;

    bspline.LengthenTime(ratio);
    double duration = bspline.GetTimeSum();
    dt = duration / double(seg_num);
    time_inc = duration - time_origin;

    std::vector<Eigen::Vector3d> point_set;
    for (double time = 0.0; time <= duration + 1e-4; time += dt)
    {
        point_set.push_back(bspline.EvaluateDeBoorT(time));
    }
    UniformBspline::ParameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
}
} // namespace scan_planner
