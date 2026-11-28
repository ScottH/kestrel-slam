// SPDX-License-Identifier: Apache-2.0
//
// kestrel/slam_system.hpp — the full system: visual-inertial odometry + loop closure.
//
// TUTORIAL NOTE
// -------------
// Two frames of reference, as in ROS's REP-105:
//   * odom: the odometry's world frame — smooth and continuous, but drifts;
//   * map:  the loop-corrected frame — globally consistent, but jumps when a loop closes.
// The loop closer estimates T_map_odom; the SLAM pose is T_map_body = T_map_odom · T_odom_body.
// Controllers that need smoothness use odom, planners that need consistency use map (Nav2 does
// exactly this with the map → odom → base_link TF chain).
//
// Maps across sessions (M6): saveMap() writes the keyframe map; a map given in the configuration
// (`mapping.map_path`) or with loadMap() is loaded before the first frame. Then the map frame is
// the SAVED map's frame, and it becomes available only once the session has relocalized in it
// (Output::localized). A ROS node publishes map → odom only from then on.

#pragma once

#include <memory>
#include <optional>

#include "kestrel/config.hpp"
#include "kestrel/loop/loop_closer.hpp"
#include "kestrel/odometry.hpp"

namespace kestrel {

class SlamSystem {
 public:
  struct Output {
    VioEstimator::Output odometry;  ///< odometry result (odom frame)
    gtsam::Pose3 T_map_odom;        ///< current drift correction
    gtsam::Pose3 T_map_body;        ///< corrected pose (map frame)
    int keyframe_id = -1;           ///< SLAM keyframe id if this frame was a keyframe
    /// T_map_odom / T_map_body are valid: always without a loaded map; with one, after
    /// relocalization.
    bool localized = true;
  };

  explicit SlamSystem(const Config& config);

  void addImu(const ImuSample& sample) { odometry_.addImu(sample); }

  /// As VisualInertialOdometry::addStereo, plus loop closure on keyframes.
  std::optional<Output> addStereo(double t, const cv::Mat& left, const cv::Mat& right,
                                  const cv::Mat& mask = cv::Mat());

  /// Waits until queued keyframes have gone through loop closure (offline runs, shutdown).
  void finish();

  /// Loads a keyframe map (before the first frame). Throws if the file is unusable.
  void loadMap(const std::string& path);
  /// Writes the map including this session (if it is part of the map). Calls finish() first.
  void saveMap(const std::string& path, const std::string& session_name = "");

  VisualInertialOdometry& odometry() { return odometry_; }
  const VisualInertialOdometry& odometry() const { return odometry_; }
  /// Null when loop closure is disabled in the configuration.
  const LoopCloser* loopCloser() const { return loop_closer_.get(); }

 private:
  Config config_;
  VisualInertialOdometry odometry_;
  std::unique_ptr<LoopCloser> loop_closer_;
  int next_keyframe_id_ = 0;
};

}  // namespace kestrel
