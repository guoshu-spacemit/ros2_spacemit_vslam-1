# SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
# Updated installation rules for the navigation module.
# 2026-12-21: Link a consumer test against the installed grid, search and optimizer libraries.
cmake_minimum_required(VERSION 3.8)
project(scan_planner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(bspline_opt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(path_searching REQUIRED)
find_package(plan_env REQUIRED)
find_package(rclcpp REQUIRED)
find_package(scan_planner_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(traj_utils REQUIRED)
find_package(visualization_msgs REQUIRED)

set(scan_planner_dependencies
  ament_index_cpp bspline_opt geometry_msgs nav_msgs path_searching plan_env
  rclcpp scan_planner_msgs sensor_msgs std_msgs tf2 tf2_geometry_msgs tf2_ros
  traj_utils visualization_msgs)

add_executable(scan_planner_node
  src/scan_planner_node.cpp
  src/scan_replan_fsm.cpp
  src/planner_manager.cpp)
target_include_directories(scan_planner_node PRIVATE include)
ament_target_dependencies(scan_planner_node ${scan_planner_dependencies})
target_link_libraries(scan_planner_node Eigen3::Eigen)

add_executable(closed_loop_controller src/closed_loop_controller.cpp)
target_include_directories(closed_loop_controller PRIVATE include)
ament_target_dependencies(closed_loop_controller
  bspline_opt geometry_msgs nav_msgs plan_env rclcpp scan_planner_msgs sensor_msgs
  std_msgs tf2 tf2_geometry_msgs tf2_ros)
target_link_libraries(closed_loop_controller Eigen3::Eigen rt)

install(TARGETS
  scan_planner_node closed_loop_controller
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(FILES launch/real_launch.py DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES config/keypoints_example.yaml DESTINATION share/${PROJECT_NAME}/config
    RENAME keypoints.example.yaml)
install(FILES include/plan_manage/plan_container.h DESTINATION include/plan_manage
    RENAME plan_container.hpp)
include("${CMAKE_CURRENT_LIST_DIR}/../../../../install_notices.cmake")
spacemit_install_go2_notices("share/${PROJECT_NAME}")
# Keep the original flat license paths available to existing packages.
install(FILES ../../../../LICENSES/GPL-3.0.txt
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  add_executable(test_planner_api test/test_planner_api.cpp)
  ament_target_dependencies(test_planner_api bspline_opt path_searching plan_env)
  target_link_libraries(test_planner_api Eigen3::Eigen)
  add_test(NAME planner_api COMMAND test_planner_api)
  add_executable(test_navigation_command_state test/test_navigation_command_state.cpp)
  target_include_directories(test_navigation_command_state PRIVATE include)
  add_test(NAME navigation_command_state COMMAND test_navigation_command_state)
  add_executable(test_reference_route test/test_reference_route.cpp)
  target_include_directories(test_reference_route PRIVATE include)
  ament_target_dependencies(test_reference_route nav_msgs)
  target_link_libraries(test_reference_route Eigen3::Eigen)
  add_test(NAME reference_route COMMAND test_reference_route)
  add_executable(test_map_alignment test/test_map_alignment.cpp)
  target_include_directories(test_map_alignment PRIVATE include)
  ament_target_dependencies(test_map_alignment nav_msgs)
  target_link_libraries(test_map_alignment Eigen3::Eigen)
  add_test(NAME map_alignment COMMAND test_map_alignment)
  add_executable(test_velocity_minimum test/test_velocity_minimum.cpp)
  target_include_directories(test_velocity_minimum PRIVATE include)
  add_test(NAME velocity_minimum COMMAND test_velocity_minimum)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_planner_startup.py TIMEOUT 30)
  add_launch_test(test/test_waypoint_parameters.py TIMEOUT 30)
endif()

ament_package()
