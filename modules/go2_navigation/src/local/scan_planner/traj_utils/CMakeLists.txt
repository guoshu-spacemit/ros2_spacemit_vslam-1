# SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
# Updated installation rules for the navigation module.
cmake_minimum_required(VERSION 3.8)
project(traj_utils)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(bspline_opt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(traj_utils src/planning_visualization.cpp src/polynomial_traj.cpp)
target_include_directories(traj_utils PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(traj_utils bspline_opt geometry_msgs rclcpp std_msgs visualization_msgs)
target_link_libraries(traj_utils Eigen3::Eigen)

install(TARGETS traj_utils EXPORT export_traj_utils
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
include("${CMAKE_CURRENT_LIST_DIR}/../../../../install_notices.cmake")
spacemit_install_go2_notices("share/${PROJECT_NAME}")
# Keep the original flat license paths available to existing packages.
install(FILES ../../../../LICENSES/GPL-3.0.txt
  DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_traj_utils HAS_LIBRARY_TARGET)
ament_export_dependencies(bspline_opt Eigen3 geometry_msgs rclcpp std_msgs visualization_msgs)
if(BUILD_TESTING)
    add_executable(test_polynomial_traj test/test_polynomial_traj.cpp)
    target_link_libraries(test_polynomial_traj traj_utils)
    add_test(NAME polynomial_traj COMMAND test_polynomial_traj)
endif()

ament_package()
