cmake_minimum_required(VERSION 3.16)
project(rtsp_preview)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(common REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mpp_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_path(EGL_INCLUDE_DIR NAMES EGL/egl.h REQUIRED)
find_library(EGL_LIBRARY NAMES EGL libEGL.so.1 REQUIRED)
find_library(GLES_LIBRARY NAMES GLESv2 libGLESv2.so.2 REQUIRED)

include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/robot_sdk.cmake")
spacemit_find_mpp()

add_library(rtsp_preview_component SHARED
  src/navigation_scene.cpp
  src/navigation_preview.cpp
  src/trajectory_gles.cpp
  src/trajectory_touch.cpp
  src/rtsp_preview_node.cpp
  src/vio_trajectory_panel.cpp)
target_include_directories(rtsp_preview_component PRIVATE
  "${EGL_INCLUDE_DIR}"
  ${MPP_INCLUDE_DIRS})
target_link_libraries(
  rtsp_preview_component common::lifecycle "${MPP_LIBRARY}" Eigen3::Eigen
  "${EGL_LIBRARY}" "${GLES_LIBRARY}" pthread)
ament_target_dependencies(
  rtsp_preview_component
  geometry_msgs nav_msgs rclcpp rclcpp_components rclcpp_lifecycle std_msgs
  mpp_msgs common sensor_msgs tf2 tf2_msgs)
rclcpp_components_register_node(
  rtsp_preview_component
  PLUGIN "rtsp_preview::RtspPreviewNode"
  EXECUTABLE rtsp_preview_node
  EXECUTOR MultiThreadedExecutor)

install(TARGETS rtsp_preview_component LIBRARY DESTINATION lib)
set(RTSP_PREVIEW_WEBRTC_GATEWAY_BINARY "" CACHE FILEPATH "Path to the compiled WebRTC gateway")
if(RTSP_PREVIEW_WEBRTC_GATEWAY_BINARY)
  install(PROGRAMS "${RTSP_PREVIEW_WEBRTC_GATEWAY_BINARY}" DESTINATION bin
    RENAME rtsp-preview-webrtc-gateway)
endif()
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/navigation_map_display.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_navigation_map_display test/test_navigation_map_display.py)
endif()

ament_package()
