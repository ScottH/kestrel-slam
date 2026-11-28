// SPDX-License-Identifier: Apache-2.0
//
// kestrel/map/keyframe_map.hpp — the persistent map: what is saved after a session and loaded at
// the start of the next one.
//
// TUTORIAL NOTE
// -------------
// Theory: docs/theory/08_place_recognition_and_loop_closure.md §"Maps across sessions".
//
// A visual map has to answer two questions for a robot that wakes up somewhere in it:
//   * "Have I been here?"  → per keyframe, its ORB descriptors (the bag-of-words database is
//                            rebuilt from them at load time, so it never goes stale), and
//   * "Where exactly am I?" → per keyframe, its optimized pose plus the 2D keypoints and stereo 3D
//                            points that PnP needs to measure the relative pose.
// The pose graph (odometry and loop edges, with their noise) is saved as well, so a later session
// can refine the map instead of only being localized in it.
//
// File format: OpenCV FileStorage (YAML, gzip-compressed when the name ends in .gz). All numeric
// arrays are written as cv::Mat in base64, i.e. their exact binary contents, so a save → load
// round trip is BIT-EXACT (test_keyframe_map). FileStorage is chosen over a custom binary
// format: it is part of OpenCV, versioned by a field we control, self-describing, and the
// metadata stays readable with `zcat map.yml.gz | head`.
//
// Version history:
//   1  keyframes (session, time, pose, keypoints, descriptors, 3D points), pose-graph edges,
//      sessions, camera and vocabulary metadata. Persistence state per point is planned for M7.

#pragma once

#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Pose3.h>

#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace kestrel {

constexpr int kKeyframeMapVersion = 1;

struct MapKeyframe {
  int id = -1;       ///< unique within the map (see LoopCloser: session × kSessionIdStride + n)
  int session = 0;   ///< which recording session created it
  double t = 0.0;    ///< sensor time of that session
  gtsam::Pose3 T_map_body;
  std::vector<cv::Point2f> keypoints;  ///< left keypoints, rectified pixels
  cv::Mat descriptors;                 ///< ORB, CV_8U, one row per keypoint
  std::vector<cv::Point3f> points;     ///< 3D in the rectified left camera, NaN without depth
};

struct MapEdge {
  int from = -1, to = -1;
  gtsam::Pose3 T_from_to;
  gtsam::Vector6 sigmas = gtsam::Vector6::Zero();  ///< rotation (rad, ×3), translation (m, ×3)
  bool loop = false;                               ///< loop closure (else odometry)
};

struct MapSession {
  int index = 0;
  std::string name;   ///< e.g. the dataset or bag it was recorded from
  double t_start = 0.0;
  int keyframes = 0;
};

struct KeyframeMap {
  int version = kKeyframeMapVersion;
  std::string vocabulary;  ///< file name of the vocabulary used (informational)
  /// Rectified camera the 3D points refer to: fx, fy, cx, cy, baseline, width, height.
  double fx = 0, fy = 0, cx = 0, cy = 0, baseline = 0;
  int width = 0, height = 0;
  std::vector<MapSession> sessions;
  std::vector<MapKeyframe> keyframes;
  std::vector<MapEdge> edges;
};

/// Writes the map (throws std::runtime_error if the file cannot be written).
void saveKeyframeMap(const KeyframeMap& map, const std::string& path);

/// Reads a map (throws std::runtime_error on a missing file, wrong format or unknown version).
KeyframeMap loadKeyframeMap(const std::string& path);

/// Exact equality of every field, bit for bit (used by the round-trip test).
bool identical(const KeyframeMap& a, const KeyframeMap& b);

}  // namespace kestrel
