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
    double t = 0.0;                            ///< the frame's time (as passed in)
    cv::Mat left;                              ///< its raw left image
    FeatureFrame frame;                        ///< its front-end output
    double track_ms = 0.0, estimate_ms = 0.0;  ///< front end, estimator (FrameResult)
    double loop_ms = 0.0;           ///< handing the keyframe to loop closure (all of it inline)
    VioEstimator::Output odometry;  ///< odometry result (odom frame)
    gtsam::Pose3 T_map_odom;        ///< current drift correction
    gtsam::Pose3 T_map_body;        ///< corrected pose (map frame)
    /// SLAM (map) keyframe id if this frame became one: an estimator keyframe that passed the
    /// map keyframe selection (LoopClosureConfig::map_keyframe_*).
    int keyframe_id = -1;
    /// T_map_odom / T_map_body are valid: always without a loaded map; with one, after
    /// relocalization.
    bool localized = true;
  };

  explicit SlamSystem(const Config& config);

  void addImu(const ImuSample& sample) { odometry_.addImu(sample); }

  /// As VisualInertialOdometry::addStereo, plus loop closure on keyframes.
  std::optional<Output> addStereo(double t, const cv::Mat& left, const cv::Mat& right,
                                  const cv::Mat& mask = cv::Mat());

  /// The steps of addStereo() (VisualInertialOdometry::track / start / collect), for running
  /// the estimator of one frame while the next is tracked (`estimator.pipelined`). Pipelined
  /// callers: track(n), collect() → result of n-1, start(); at the end collect() the last one.
  bool track(double t, const cv::Mat& left, const cv::Mat& right, const cv::Mat& mask = cv::Mat()) {
    return odometry_.track(t, left, right, mask);
  }
  void start() { odometry_.start(); }
  std::optional<Output> collect();
  bool started() const { return odometry_.started(); }
  bool resultReady() const { return odometry_.resultReady(); }
  bool pipelined() const { return odometry_.pipelined(); }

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
  LoopCloser* loopCloser() { return loop_closer_.get(); }
  /// Estimator keyframes that the map keyframe selection kept out of the map so far.
  int skippedKeyframes() const { return skipped_keyframes_; }

 private:
  Config config_;
  VisualInertialOdometry odometry_;
  std::unique_ptr<LoopCloser> loop_closer_;
  int next_keyframe_id_ = 0;
  /// Map keyframe selection by motion (LoopClosureConfig::map_keyframe_*).
  bool isMapKeyframe(const VioEstimator::Output& odo, const FeatureFrame& frame) const;
  std::optional<gtsam::Pose3> last_map_pose_;  ///< odom frame
  double last_map_t_ = 0.0;
  int skipped_keyframes_ = 0;
  int span_ = 1;  ///< estimator keyframes since the last map keyframe (incl. this one)
};

}  // namespace kestrel
