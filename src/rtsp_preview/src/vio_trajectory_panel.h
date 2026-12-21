/**
 * @file vio_trajectory_panel.h
 * @brief Build a gravity-aligned trajectory from VIO poses for the preview.
 */
#ifndef VIO_TRAJECTORY_PANEL_H
#define VIO_TRAJECTORY_PANEL_H

#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <string>

#include <Eigen/Geometry>

#include "trajectory_gles.h"
#include "trajectory_touch.h"

namespace rtsp_preview
{

class VioTrajectoryPanel
{
public:
    static constexpr int kWidth = 608;
    static constexpr int kHeight = 400;
    using Clock = std::chrono::steady_clock;

    struct DisplayStatus
    {
        std::optional<int> yaw_deg;
        bool stale{false};
    };

    VioTrajectoryPanel(
        Eigen::Vector3d base_from_left_translation, Eigen::Quaterniond base_from_left_rotation);
    void UpdatePose(const std::string& world_frame, std::int64_t timestamp_ns,
        const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation, bool new_publisher);
    void UpdateGravity(const std::string& world_frame, const Eigen::Vector3d& gravity);
    DisplayStatus Draw(
        TrajectoryMesh& mesh, Clock::time_point now, const TrajectoryView& orbit = {}) const;

private:
    struct Pose
    {
        Eigen::Vector3d position;
        Eigen::Quaterniond orientation;
        std::int64_t timestamp_ns;
    };

    struct Point
    {
        Eigen::Vector3d position;
        std::int64_t timestamp_ns;
        bool begins_segment;
    };

    Eigen::Vector3d base_from_left_translation_;
    Eigen::Quaterniond left_from_base_rotation_;
    mutable std::mutex mutex_;
    std::string world_frame_;
    std::optional<Pose> first_pose_;
    std::optional<Pose> pose_;
    std::deque<Point> points_;
    std::string gravity_frame_;
    std::optional<Eigen::Vector3d> up_;
    Clock::time_point received_at_{};
};

}  // namespace rtsp_preview

#endif  // VIO_TRAJECTORY_PANEL_H
