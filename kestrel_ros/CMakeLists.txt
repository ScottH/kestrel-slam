# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(kestrel_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(KESTREL_WARNINGS_AS_ERRORS "Treat compiler warnings as errors (CI)" OFF)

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
find_package(kestrel_core REQUIRED)
find_package(kestrel_interfaces REQUIRED)
find_package(rosbag2_interfaces REQUIRED)
# Laser-frame filtering reads the Orbbec driver's per-frame metadata. Optional: without the
# driver's messages the node builds and runs, and ignores the `laser_metadata` parameter.
find_package(orbbec_camera_msgs QUIET)
find_package(nlohmann_json QUIET)

set(warnings -Wall -Wextra $<$<BOOL:${KESTREL_WARNINGS_AS_ERRORS}>:-Werror>)

# ROS ↔ Kestrel conversions (unit tested without a ROS graph).
add_library(kestrel_ros_conversions SHARED src/conversions.cpp)
target_include_directories(kestrel_ros_conversions PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(kestrel_ros_conversions PUBLIC
  kestrel_core::kestrel_core
  ${builtin_interfaces_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS} ${visualization_msgs_TARGETS})
target_compile_options(kestrel_ros_conversions PRIVATE ${warnings})

# The node is built as a component (loadable into a container next to the camera driver for
# zero-copy intra-process image transport) and as a standalone executable.
add_library(kestrel_node_component SHARED src/kestrel_node.cpp)
target_link_libraries(kestrel_node_component
  kestrel_ros_conversions
  rclcpp::rclcpp
  rclcpp_components::component
  message_filters::message_filters
  tf2_ros::tf2_ros
  ${kestrel_interfaces_TARGETS}
  ${rosbag2_interfaces_TARGETS}
)
if(orbbec_camera_msgs_FOUND AND nlohmann_json_FOUND)
  target_link_libraries(kestrel_node_component ${orbbec_camera_msgs_TARGETS}
    nlohmann_json::nlohmann_json)
  target_compile_definitions(kestrel_node_component PRIVATE KESTREL_WITH_ORBBEC)
  message(STATUS "kestrel_ros: laser-frame filtering enabled (orbbec_camera_msgs)")
endif()
target_compile_options(kestrel_node_component PRIVATE ${warnings})
rclcpp_components_register_node(kestrel_node_component
  PLUGIN "kestrel_ros::KestrelNode"
  EXECUTABLE kestrel_node
)

install(TARGETS kestrel_ros_conversions kestrel_node_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_link_libraries(test_conversions kestrel_ros_conversions)
endif()

ament_package()
