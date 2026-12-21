/**
 * @file planning_visualization.h
 * @brief Publish local plans and waypoints as ROS visualization markers.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Corrected the modification date.
 * Added a configurable frame for trajectory markers.
 * Includes code from EGO-Planner (GPLv3).
 * Attribution and modification notice added on 2026-12-19.
 */
#ifndef PLANNING_VISUALIZATION_H
#define PLANNING_VISUALIZATION_H

#include <Eigen/Eigen>
#include <algorithm>
#include <bspline_opt/uniform_bspline.h>
#include <geometry_msgs/msg/point.hpp>
#include <iostream>
#include <traj_utils/polynomial_traj.h>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <stdlib.h>

namespace scan_planner
{
class PlanningVisualization
{
private:
    using MarkerPublisher = rclcpp::Publisher<visualization_msgs::msg::Marker>;
    using MarkerArrayPublisher = rclcpp::Publisher<visualization_msgs::msg::MarkerArray>;
    rclcpp::Node* node_{nullptr};
    std::string frame_id_;

    MarkerPublisher::SharedPtr goal_point_pub;
    MarkerPublisher::SharedPtr global_list_pub;
    MarkerPublisher::SharedPtr init_list_pub;
    MarkerPublisher::SharedPtr optimal_list_pub;
    MarkerPublisher::SharedPtr a_star_list_pub;

public:
    PlanningVisualization(/* args */) {}

    ~PlanningVisualization() {}

    explicit PlanningVisualization(rclcpp::Node* node);

    typedef std::shared_ptr<PlanningVisualization> Ptr;

    void DisplayMarkerList(const MarkerPublisher::SharedPtr& pub,
        const std::vector<Eigen::Vector3d>& list, double scale, Eigen::Vector4d color, int id);
    void GeneratePathDisplayArray(visualization_msgs::msg::MarkerArray& array,
        const std::vector<Eigen::Vector3d>& list, double scale, Eigen::Vector4d color, int id);
    void GenerateArrowDisplayArray(visualization_msgs::msg::MarkerArray& array,
        const std::vector<Eigen::Vector3d>& list, double scale, Eigen::Vector4d color, int id);
    void DisplayGoalPoint(
        Eigen::Vector3d goal_point, Eigen::Vector4d color, const double scale, int id);
    void DisplayGlobalPathList(std::vector<Eigen::Vector3d> global_pts, const double scale, int id);
    void DisplayInitPathList(std::vector<Eigen::Vector3d> init_pts, const double scale, int id);
    void DisplayOptimalList(Eigen::MatrixXd optimal_pts, int id);
    void DisplayOptimalTraj(UniformBspline position_traj, int id);
    void DisplayAStarList(std::vector<std::vector<Eigen::Vector3d>> a_star_paths, int id);
    void DisplayArrowList(const MarkerArrayPublisher::SharedPtr& pub,
        const std::vector<Eigen::Vector3d>& list, double scale, Eigen::Vector4d color, int id);
};
} // namespace scan_planner
#endif // PLANNING_VISUALIZATION_H
