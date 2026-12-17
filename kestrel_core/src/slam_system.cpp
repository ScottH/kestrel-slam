// SPDX-License-Identifier: Apache-2.0
//
// Odometry + loop closure. See kestrel/slam_system.hpp.

#include "kestrel/slam_system.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <stdexcept>

#include "kestrel/common/logging.hpp"

namespace kestrel {

SlamSystem::SlamSystem(const Config& config) : config_(config), odometry_(config) {
  if (!config.loop_closure.enable) return;
  std::unique_ptr<PlaceRecognizer> recognizer;
  const std::string& voc = config.loop_closure.vocabulary_path;
  if (voc.empty() || !std::filesystem::exists(voc)) {
    KLOG_WARN("loop closure: vocabulary '" << voc
                                           << "' not found (train one with train_vocabulary)");
  } else {
    recognizer = makeFbowPlaceRecognizer(voc);
    KLOG_INFO("loop closure: vocabulary " << voc);
  }
  // The rig is shared with the odometry (same calibration and rectification).
  loop_closer_ = std::make_unique<LoopCloser>(
      config.loop_closure,
      std::shared_ptr<const StereoRig>(&odometry_.rig(), [](const StereoRig*) {}),
      std::move(recognizer), config.mapping);
  if (!config.mapping.map_path.empty()) loadMap(config.mapping.map_path);
}

void SlamSystem::loadMap(const std::string& path) {
  if (!loop_closer_) throw std::runtime_error("loadMap: loop closure is disabled");
  if (next_keyframe_id_ > 0) throw std::runtime_error("loadMap: call before the first frame");
  loop_closer_->loadMap(loadKeyframeMap(path), config_.mapping.fix_loaded_map);
  // The voxel map of the previous session(s), if saved: its changes are then detected too.
  if (std::filesystem::exists(path + ".voxels.ot")) loop_closer_->loadVoxels(path + ".voxels.ot");
  KLOG_INFO("map loaded from " << path);
}

void SlamSystem::saveMap(const std::string& path, const std::string& session_name) {
  if (!loop_closer_) throw std::runtime_error("saveMap: loop closure is disabled");
  finish();
  KeyframeMap map = loop_closer_->exportMap(session_name);
  map.vocabulary = std::filesystem::path(config_.loop_closure.vocabulary_path).filename().string();
  map.width = config_.camera.width;
  map.height = config_.camera.height;
  saveKeyframeMap(map, path);
  if (loop_closer_->hasVoxels()) loop_closer_->saveVoxels(path + ".voxels.ot");
  KLOG_INFO("map saved to " << path << ": " << map.keyframes.size() << " keyframes, "
                            << map.edges.size() << " edges, " << map.sessions.size()
                            << " session(s)");
}

std::optional<SlamSystem::Output> SlamSystem::addStereo(double t, const cv::Mat& left,
                                                        const cv::Mat& right, const cv::Mat& mask) {
  if (odometry_.started()) throw std::logic_error("addStereo: a started frame was not collected");
  if (!track(t, left, right, mask)) return std::nullopt;
  start();
  return collect();
}

std::optional<SlamSystem::Output> SlamSystem::collect() {
  auto result = odometry_.collect();
  if (!result) return std::nullopt;
  const auto& odo = result->odometry;
  Output out;
  out.t = result->t;
  out.left = result->left;
  out.frame = std::move(result->frame);
  out.track_ms = result->track_ms;
  out.estimate_ms = result->estimate_ms;
  out.odometry = odo;
  if (loop_closer_ && odo.initialized && odo.is_keyframe && !isMapKeyframe(odo, out.frame)) {
    ++skipped_keyframes_;
    ++span_;
  } else if (loop_closer_ && odo.initialized && odo.is_keyframe) {
    last_map_pose_ = odo.state.pose();
    last_map_t_ = odo.t;
    const auto t0 = std::chrono::steady_clock::now();
    out.keyframe_id = next_keyframe_id_++;
    loop_closer_->addKeyframe(
        {out.keyframe_id, odo.t, odo.state.pose(), result->left, result->right, span_});
    span_ = 1;
    out.loop_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  }
  out.T_map_odom = loop_closer_ ? loop_closer_->mapFromOdom() : gtsam::Pose3();
  out.T_map_body = out.T_map_odom * odo.state.pose();
  out.localized = !loop_closer_ || loop_closer_->relocalized();
  return out;
}

bool SlamSystem::isMapKeyframe(const VioEstimator::Output& odo, const FeatureFrame& frame) const {
  const auto& lc = config_.loop_closure;
  if (lc.map_keyframe_min_distance_m <= 0 && lc.map_keyframe_min_angle_deg <= 0) return true;
  if (!last_map_pose_ || odo.reset || !loop_closer_->relocalized()) return true;
  if (odo.t - last_map_t_ >= lc.map_keyframe_max_interval_s - 1e-6) return true;
  int stereo = 0;
  for (const auto& f : frame.features) stereo += f.has_right ? 1 : 0;
  if (stereo < config_.estimator.min_keyframe_tracks) return true;
  const gtsam::Pose3 delta = last_map_pose_->between(odo.state.pose());
  if (lc.map_keyframe_min_distance_m > 0 &&
      delta.translation().norm() >= lc.map_keyframe_min_distance_m)
    return true;
  return lc.map_keyframe_min_angle_deg > 0 &&
         delta.rotation().axisAngle().second >= lc.map_keyframe_min_angle_deg * M_PI / 180.0;
}

void SlamSystem::finish() {
  if (!loop_closer_) return;
  loop_closer_->waitUntilIdle();
  loop_closer_->finalizeVoxels();  // the voxel map at the final, loop-corrected poses
}

}  // namespace kestrel
