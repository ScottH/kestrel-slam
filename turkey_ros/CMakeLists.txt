# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(turkey_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(TURKEY_WARNINGS_AS_ERRORS "Treat compiler warnings as errors (CI)" OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(turkey_core REQUIRED)
find_package(turkey_interfaces REQUIRED)
find_package(rosbag2_interfaces REQUIRED)
# Laser-frame filtering reads the Orbbec driver's per-frame metadata. Optional: without the
# driver's messages the node builds and runs, and ignores the `laser_metadata` parameter.
find_package(orbbec_camera_msgs QUIET)
find_package(nlohmann_json QUIET)

set(warnings -Wall -Wextra $<$<BOOL:${TURKEY_WARNINGS_AS_ERRORS}>:-Werror>)

# ROS ↔ Turkey conversions (unit tested without a ROS graph).
add_library(turkey_ros_conversions SHARED src/conversions.cpp)
target_include_directories(turkey_ros_conversions PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(turkey_ros_conversions PUBLIC
  turkey_core::turkey_core
  ${builtin_interfaces_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS} ${visualization_msgs_TARGETS})
target_compile_options(turkey_ros_conversions PRIVATE ${warnings})

# The node is built as a component (loadable into a container next to the camera driver for
# zero-copy intra-process image transport) and as a standalone executable.
add_library(turkey_node_component SHARED src/turkey_node.cpp)
target_link_libraries(turkey_node_component
  turkey_ros_conversions
  rclcpp::rclcpp
  rclcpp_components::component
  message_filters::message_filters
  tf2_ros::tf2_ros
  ${turkey_interfaces_TARGETS}
  ${rosbag2_interfaces_TARGETS}
)
if(orbbec_camera_msgs_FOUND AND nlohmann_json_FOUND)
  target_link_libraries(turkey_node_component ${orbbec_camera_msgs_TARGETS}
    nlohmann_json::nlohmann_json)
  target_compile_definitions(turkey_node_component PRIVATE TURKEY_WITH_ORBBEC)
  message(STATUS "turkey_ros: laser-frame filtering enabled (orbbec_camera_msgs)")
endif()
target_compile_options(turkey_node_component PRIVATE ${warnings})
rclcpp_components_register_node(turkey_node_component
  PLUGIN "turkey_ros::TurkeyNode"
  EXECUTABLE turkey_node
)

install(TARGETS turkey_ros_conversions turkey_node_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_link_libraries(test_conversions turkey_ros_conversions)
endif()

ament_package()
