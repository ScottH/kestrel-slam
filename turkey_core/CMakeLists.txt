# SPDX-License-Identifier: Apache-2.0
#
# turkey_core — the ROS-independent SLAM library.
#
# Builds two ways:
#   * inside a colcon workspace (ament_cmake found)  → installs as a ROS 2 package
#   * standalone:  cmake -S turkey_core -B build && cmake --build build && ctest --test-dir build
cmake_minimum_required(VERSION 3.16)
project(turkey_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)  # for clangd / VS Code IntelliSense
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)  # SLAM is unusably slow in Debug
endif()

option(TURKEY_BUILD_TESTS "Build unit tests" ON)
option(TURKEY_WARNINGS_AS_ERRORS "Treat compiler warnings as errors (CI)" OFF)

# ------------------------------------------------------------------------------------------------
# Dependencies
# ------------------------------------------------------------------------------------------------
find_package(ament_cmake QUIET)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs videoio features2d video calib3d)
find_package(GTSAM 4.2 REQUIRED)  # poses, IMU preintegration, factor graphs, iSAM2
# Fixed-lag smoothers are in gtsam_unstable up to GTSAM 4.2 (core library from 4.3 on).
find_package(GTSAM_UNSTABLE QUIET)
if(TARGET gtsam_unstable)
  set(TURKEY_GTSAM_UNSTABLE gtsam_unstable)
endif()
# FBoW (bag-of-words for loop closure) is built into the Docker image (docker/Dockerfile).
find_path(FBOW_INCLUDE_DIR fbow/fbow.h REQUIRED)
find_package(octomap REQUIRED)  # dense occupancy (M8): Ubuntu's liboctomap-dev
find_library(FBOW_LIBRARY NAMES fbow REQUIRED)
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(TURKEY_YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(TURKEY_YAML_TARGET yaml-cpp)
endif()
find_package(Threads REQUIRED)

configure_file(include/turkey/version.hpp.in
               ${CMAKE_CURRENT_BINARY_DIR}/generated/turkey/version.hpp @ONLY)

# ------------------------------------------------------------------------------------------------
# Library
# ------------------------------------------------------------------------------------------------
add_library(turkey_core
  src/logging.cpp
  src/config.cpp
  src/euroc.cpp
  src/dynamic_heat_grid.cpp
  src/dynamic_overlay.cpp
  src/corner_detector.cpp
  src/feature_tracker.cpp
  src/imu.cpp
  src/keyframe_covariance.cpp
  src/keyframe_map.cpp
  src/loop_closer.cpp
  src/odometry.cpp
  src/persistence_filter.cpp
  src/persistence_observer.cpp
  src/place_recognizer.cpp
  src/slam_system.cpp
  src/stereo_rig.cpp
  src/trajectory_io.cpp
  src/voxel_map.cpp
  src/vio_estimator.cpp
)
target_include_directories(turkey_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/generated>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(turkey_core PUBLIC
  Eigen3::Eigen
  ${OpenCV_LIBS}
  gtsam
  ${TURKEY_GTSAM_UNSTABLE}
  ${FBOW_LIBRARY}
  ${TURKEY_YAML_TARGET}
  Threads::Threads
)
target_include_directories(turkey_core SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
target_include_directories(turkey_core SYSTEM PRIVATE ${FBOW_INCLUDE_DIR} ${OCTOMAP_INCLUDE_DIRS})
target_link_libraries(turkey_core PRIVATE ${OCTOMAP_LIBRARIES})
# -Wno-error=maybe-uninitialized: GCC 13 reports false positives inside Eigen's SVD when it is
# instantiated through GTSAM headers (a known GCC/Eigen issue). It stays a warning, just not fatal.
target_compile_options(turkey_core PRIVATE -Wall -Wextra -Wpedantic
  $<$<BOOL:${TURKEY_WARNINGS_AS_ERRORS}>:-Werror -Wno-error=maybe-uninitialized>)
set_target_properties(turkey_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ------------------------------------------------------------------------------------------------
# Command-line tools
# ------------------------------------------------------------------------------------------------
add_executable(turkey_info apps/turkey_info.cpp)
target_link_libraries(turkey_info PRIVATE turkey_core)
add_executable(run_frontend apps/run_frontend.cpp)
add_executable(run_vio apps/run_vio.cpp)
target_link_libraries(run_vio PRIVATE turkey_core)
add_executable(train_vocabulary apps/train_vocabulary.cpp)
target_link_libraries(train_vocabulary PRIVATE turkey_core)

# Optional: Foxglove visualization (live WebSocket + MCAP). Built when the Foxglove SDK is found
# (the dev image ships it in /opt/foxglove-sdk); turkey_core itself never depends on it.
find_package(foxglove-sdk CONFIG QUIET HINTS $ENV{FOXGLOVE_SDK_ROOT} /opt/foxglove-sdk)
if(foxglove-sdk_FOUND)
  foxglove_sdk_add_cpp_library(turkey_foxglove_sdk TYPE STATIC REMOTE_ACCESS OFF)
  set_target_properties(turkey_foxglove_sdk PROPERTIES POSITION_INDEPENDENT_CODE ON)
  add_library(turkey_viz src/foxglove_visualizer.cpp src/map_view.cpp)
  target_link_libraries(turkey_viz PUBLIC turkey_core PRIVATE turkey_foxglove_sdk)
  target_compile_options(turkey_viz PRIVATE -Wall -Wextra)
  set_target_properties(turkey_viz PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_link_libraries(run_vio PRIVATE turkey_viz)
  target_compile_definitions(run_vio PRIVATE TURKEY_WITH_FOXGLOVE)
  # A saved map in Foxglove, without camera, bag or ROS (docs/visualization.md).
  add_executable(turkey_map_view apps/turkey_map_view.cpp)
  target_link_libraries(turkey_map_view PRIVATE turkey_viz)
  install(TARGETS turkey_map_view RUNTIME DESTINATION lib/${PROJECT_NAME})
  message(STATUS "Foxglove SDK found: building turkey_viz")
else()
  message(STATUS "Foxglove SDK not found: visualization disabled")
endif()
target_link_libraries(run_frontend PRIVATE turkey_core)

# ------------------------------------------------------------------------------------------------
# Tests
# ------------------------------------------------------------------------------------------------
if(TURKEY_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  include(GoogleTest)
  set(TURKEY_TESTS
    test_config
    test_corner_detector
    test_dynamic
    test_euroc
    test_feature_tracker
    test_gtsam_smoke
    test_imu
    test_keyframe_map
    test_lifelong
    test_loop_closure
    test_odometry
    test_persistence
    test_stereo_rig
    test_vio_estimator
    test_voxel_map
  )
  foreach(test_name IN LISTS TURKEY_TESTS)
    add_executable(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} PRIVATE turkey_core GTest::gtest_main)
    gtest_discover_tests(${test_name} DISCOVERY_TIMEOUT 30
      PROPERTIES ENVIRONMENT "TURKEY_REPO_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/..")
  endforeach()
  if(TARGET turkey_viz)
    add_executable(test_foxglove_visualizer test/test_foxglove_visualizer.cpp)
    target_link_libraries(test_foxglove_visualizer PRIVATE turkey_viz GTest::gtest_main)
    gtest_discover_tests(test_foxglove_visualizer DISCOVERY_TIMEOUT 30)
  endif()
endif()

# ------------------------------------------------------------------------------------------------
# Install / export (so turkey_ros can `find_package(turkey_core)`)
# ------------------------------------------------------------------------------------------------
install(DIRECTORY include/ DESTINATION include FILES_MATCHING PATTERN "*.hpp")
install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/generated/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(TARGETS turkey_core EXPORT turkey_coreTargets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS turkey_info run_frontend run_vio train_vocabulary RUNTIME DESTINATION lib/${PROJECT_NAME})

if(ament_cmake_FOUND)
  ament_export_targets(turkey_coreTargets HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3 OpenCV GTSAM yaml-cpp)
  if(TURKEY_GTSAM_UNSTABLE)
    ament_export_dependencies(GTSAM_UNSTABLE)
  endif()
  ament_package()
else()
  install(EXPORT turkey_coreTargets NAMESPACE turkey_core:: DESTINATION lib/cmake/turkey_core)
endif()
