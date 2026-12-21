# SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
# Updated installation rules for the navigation module.
cmake_minimum_required(VERSION 3.8)
project(scan_planner_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Bspline.msg"
  "msg/DataDisp.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

include("${CMAKE_CURRENT_LIST_DIR}/../../../../install_notices.cmake")
spacemit_install_go2_notices("share/${PROJECT_NAME}")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
