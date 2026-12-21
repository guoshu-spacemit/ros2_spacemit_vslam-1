cmake_minimum_required(VERSION 3.16)
project(navigation_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(common REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Threads REQUIRED)

include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/robot_sdk.cmake")
spacemit_find_mpp()

add_executable(navigation_bridge_node src/navigation_bridge_node.cpp src/depth_sampling.cpp)
target_include_directories(navigation_bridge_node PRIVATE include ${MPP_INCLUDE_DIRS})
ament_target_dependencies(navigation_bridge_node common geometry_msgs nav_msgs rclcpp std_msgs tf2_ros)
target_link_libraries(navigation_bridge_node "${MPP_LIBRARY}" Threads::Threads rt)

install(TARGETS navigation_bridge_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  foreach(test_name IN ITEMS
      navigation_tf_contract_test localized_map_contract_test map_alignment_test
      pending_depth_expiry_test)
    add_executable(${test_name} test/${test_name}.cpp)
    target_include_directories(${test_name} PRIVATE include)
    target_compile_options(${test_name} PRIVATE -UNDEBUG)
    target_link_libraries(${test_name} Threads::Threads)
    add_test(NAME ${test_name} COMMAND ${test_name})
  endforeach()
  set_tests_properties(pending_depth_expiry_test PROPERTIES TIMEOUT 15)
  add_executable(depth_sampling_test test/depth_sampling_test.cpp src/depth_sampling.cpp)
  target_include_directories(depth_sampling_test PRIVATE include)
  target_compile_options(depth_sampling_test PRIVATE -UNDEBUG)
  add_test(NAME depth_sampling_test COMMAND depth_sampling_test)
endif()

ament_export_include_directories(include)
ament_package()
