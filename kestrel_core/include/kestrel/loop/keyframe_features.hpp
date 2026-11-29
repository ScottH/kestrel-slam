// SPDX-License-Identifier: Apache-2.0
//
// kestrel/loop/keyframe_features.hpp — what a keyframe stores for place recognition,
// verification and map maintenance (shared by LoopCloser and PersistenceObserver).

#pragma once

#include <cmath>
#include <opencv2/core.hpp>
#include <vector>

namespace kestrel {

/// The geometric description of a keyframe.
struct KeyframeFeatures {
  std::vector<cv::Point2f> rectified;  ///< left keypoints, rectified pixels
  cv::Mat descriptors;                 ///< ORB, one row per keypoint
  std::vector<cv::Point3f> points;     ///< 3D in the rectified left camera (NaN: no depth/pruned)
  std::vector<float> angles;           ///< ORB keypoint orientation [deg] (guided re-detection)
  std::vector<int> octaves;            ///< ORB pyramid level of each keypoint
  int with_depth = 0;
};

/// The one test for "this keypoint has a 3D point" (no stereo depth, or pruned: all NaN).
inline bool hasDepth(const cv::Point3f& p) {
  return std::isfinite(p.x) && std::isfinite(p.z) && p.z > 0;
}

}  // namespace kestrel
