// SPDX-License-Identifier: Apache-2.0
//
// kestrel/mapping/persistence_observer.hpp — turning a revisit into persistence evidence.
//
// TUTORIAL NOTE
// -------------
// Theory: docs/theory/09_lifelong_mapping.md §4–5.
//
// The persistence filter is only as good as its observations. When a localized keyframe Q looks
// at a place the map has seen, every 3D point of a nearby map keyframe M is checked:
//
//   1. Should Q see it?  Project it with Q's (loop-corrected) pose: in the image, in front, in
//      range, and seen from a similar direction (descriptors are only valid for moderate viewpoint
//      change). Otherwise: no observation.
//   2. What is at that pixel now? Q's stereo pair gives a dense disparity (OpenCV StereoBM), so a
//      measured depth d to compare with the predicted depth d̂, with a tolerance that grows like
//      d̂² (stereo depth noise σ_z = d̂² σ_disp / (f b)):
//        d < d̂ − tol   something is IN FRONT: occluded (a person, a new pallet) → no observation
//        d > d̂ + tol   we see THROUGH where the point was: the surface is gone → missed
//        otherwise     the surface is there: detected if Q's ORB descriptor AT THE PREDICTED
//                      SPOT matches the stored one, missed if not (replaced by something else)
//        no depth      descriptor only, with a higher miss probability
//   3. Update the point's filter (at most once per `persistence_min_interval_s`, because twenty
//      views 50 ms apart are not twenty independent observations) and prune it if its
//      posterior drops below `persistence_prune_threshold`.
// Pruned points get NaN coordinates, so verification (PnP) no longer uses them.
//
// "Detected" is GUIDED: the descriptor is computed at the projected position, with the stored
// keypoint's orientation (plus the camera's roll change) and pyramid level (plus the change in
// distance), and compared with the stored descriptor. Asking instead whether Q's own ORB
// detector happened to fire within a few pixels measured a ~57 % miss rate on unchanged
// surfaces (detector repeatability), which pruned static points after a few sessions.
// Maps without orientations (version 1) fall back to that nearby-keypoint test.
//
// The caller (LoopCloser) only calls this when the pose is trustworthy — shortly after a verified
// loop or relocalization — because a pose error looks exactly like a changed world.

#pragma once

#include <gtsam/geometry/Pose3.h>

#include <memory>
#include <opencv2/core.hpp>
#include <vector>

#include "kestrel/config.hpp"
#include "kestrel/loop/keyframe_features.hpp"
#include "kestrel/mapping/persistence_filter.hpp"
#include "kestrel/sensors/stereo_rig.hpp"

namespace kestrel {

/// Persistence state of a keyframe's points (aligned with KeyframeFeatures::points).
struct PointStates {
  std::vector<PersistenceFilter> filters;
  std::vector<uint8_t> pruned;
  int with_depth = 0;  ///< points that had depth when created
  int pruned_count = 0;
  /// Fresh filters, born at time t, for every point of `features`.
  static PointStates fresh(const KeyframeFeatures& features, double t, double lifetime_s);
};

struct PersistenceStats {
  int keyframes_checked = 0;  ///< (query, map keyframe) pairs examined
  int detected = 0, missed = 0, seen_through = 0, occluded = 0, no_depth = 0, pruned = 0;
  int observations() const { return detected + missed + seen_through; }
  PersistenceStats& operator+=(const PersistenceStats& o);
};

class PersistenceObserver {
 public:
  PersistenceObserver(const MappingConfig& config, std::shared_ptr<const StereoRig> rig);

  /// Dense disparity of a raw stereo pair, in rectified left pixels (CV_32F, ≤ 0 = invalid).
  cv::Mat disparity(const cv::Mat& left_raw, const cv::Mat& right_raw) const;

  /// Observes the points of map keyframe M from query keyframe Q at time t (see file comment).
  /// `query_disparity` is disparity() of Q's images (may be empty: descriptor-only).
  /// `query_left_raw` is Q's raw left image (for guided descriptors; may be empty).
  void observe(double t, const gtsam::Pose3& T_map_query, const KeyframeFeatures& query,
               const cv::Mat& query_left_raw, const cv::Mat& query_disparity,
               const gtsam::Pose3& T_map_mapkf, KeyframeFeatures* mapkf, PointStates* states,
               PersistenceStats* stats) const;

 private:
  /// Median valid disparity in a 3×3 window (0 if none).
  float disparityAt(const cv::Mat& disparity, float u, float v) const;

  MappingConfig config_;
  std::shared_ptr<const StereoRig> rig_;
};

}  // namespace kestrel
