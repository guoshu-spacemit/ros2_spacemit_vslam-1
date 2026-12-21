# SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
# Updated installation rules for the navigation module.
cmake_minimum_required(VERSION 3.8)
project(plan_env)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(fastcdr REQUIRED)
find_package(fastrtps REQUIRED)
find_package(fastrtps_cmake_module REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

option(PLAN_ENV_ENABLE_RVV "Enable RISC-V Vector kernels in the grid map" OFF)

add_library(plan_env src/grid_map.cpp src/raycast.cpp)
if(PLAN_ENV_ENABLE_RVV)
  if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^riscv64")
    message(FATAL_ERROR "PLAN_ENV_ENABLE_RVV requires a RISC-V 64-bit target")
  endif()
  target_sources(plan_env PRIVATE src/grid_map_rvv.cpp)
  target_compile_definitions(plan_env PRIVATE PLAN_ENV_USE_RVV)
  set_source_files_properties(src/grid_map_rvv.cpp PROPERTIES COMPILE_OPTIONS "-march=rv64gcv")
endif()
target_include_directories(plan_env PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(plan_env
  geometry_msgs message_filters nav_msgs rclcpp
  sensor_msgs visualization_msgs
)
target_link_libraries(plan_env Eigen3::Eigen rt)
target_link_libraries(plan_env
  fastcdr fastrtps
  nav_msgs::nav_msgs__rosidl_typesupport_fastrtps_cpp
  sensor_msgs::sensor_msgs__rosidl_typesupport_fastrtps_cpp)

add_executable(scan_map_visualizer src/map_visualizer.cpp)
target_include_directories(scan_map_visualizer PRIVATE include)
ament_target_dependencies(scan_map_visualizer rclcpp sensor_msgs)
target_link_libraries(scan_map_visualizer rt)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_navigation_shm test/test_navigation_shm.cpp)
  target_include_directories(test_navigation_shm PRIVATE include)
  target_link_libraries(test_navigation_shm rt)
  add_test(NAME navigation_shm COMMAND test_navigation_shm)
  set_tests_properties(navigation_shm PROPERTIES TIMEOUT 10)
  add_executable(test_map_visualization_shm test/test_map_visualization_shm.cpp)
  target_include_directories(test_map_visualization_shm PRIVATE include)
  target_link_libraries(test_map_visualization_shm rt)
  add_test(NAME map_visualization_shm COMMAND test_map_visualization_shm)
  set_tests_properties(map_visualization_shm PROPERTIES TIMEOUT 10)
endif()

install(TARGETS plan_env EXPORT export_plan_env
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS scan_map_visualizer RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
# Keep previously installed include paths usable for external SCAN nodes.
foreach(header IN ITEMS map_visualization_clouds map_visualization_shm navigation_shm
    ros2_native_dds xyz_cloud)
    install(FILES include/plan_env/${header}.h DESTINATION include/plan_env RENAME ${header}.hpp)
endforeach()
include("${CMAKE_CURRENT_LIST_DIR}/../../../../install_notices.cmake")
spacemit_install_go2_notices("share/${PROJECT_NAME}")
# Keep the original flat license paths available to existing packages.
install(FILES ../../../../LICENSES/GPL-3.0.txt
  DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_plan_env HAS_LIBRARY_TARGET)
ament_export_dependencies(
  Eigen3 fastcdr fastrtps geometry_msgs message_filters nav_msgs
  rclcpp sensor_msgs visualization_msgs)
ament_package()
