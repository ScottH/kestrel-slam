// SPDX-License-Identifier: Apache-2.0
//
// kestrel/viz/map_view.hpp — a saved map (M6 keyframe map + M8 voxel map) shown in Foxglove,
// without a camera, a bag or ROS. Used by the kestrel_map_view app.
//
// TUTORIAL NOTE
// -------------
// A saved map is the loop closer's state frozen to disk: every keyframe's optimized pose (in the
// map frame) and session, the pose-graph edges (odometry and loop closures), each keyframe's 3D
// points with their persistence state (M7), and next to it the OctoMap voxel map. Showing it is
// the same drawing the live system does, fed from the file instead of the running loop closer.

#pragma once

#include <string>
#include <utility>
#include <vector>

#include "kestrel/config.hpp"
#include "kestrel/map/keyframe_map.hpp"
#include "kestrel/mapping/voxel_map.hpp"
#include "kestrel/sensors/stereo_rig.hpp"
#include "kestrel/viz/foxglove_visualizer.hpp"

namespace kestrel {

struct MapViewSummary {
  double t = 0.0;  ///< the time the map is shown at: its newest keyframe
  int sessions = 0, keyframes = 0, odometry_edges = 0, loop_edges = 0;
  int points = 0;   ///< map points with depth (all keyframes that are not stale)
  int voxels = -1;  ///< occupied voxels; -1 without a voxel file
};

/// A saved map, prepared once for display, all at the time of its newest keyframe.
class SavedMapView {
 public:
  /// `rig` places the points (body → rectified left camera); `mapping` gives the voxel and
  /// persistence settings; `voxel_path`: the OctoMap file saved next to the map
  /// (`<map>.voxels.ot`), skipped if empty or missing.
  SavedMapView(const KeyframeMap& map, const StereoRig& rig, const MappingConfig& mapping,
               const std::string& voxel_path = "");

  /// Logs it to `viz` (as often as needed, e.g. again for late WebSocket clients):
  ///  * /map/sessions: each session's keyframe path (own colour, named) and the loop edges,
  ///  * /map/points: the keyframes' 3D points coloured by persistence (probability still there),
  ///  * /map/voxels and /map/grid: the voxel map and its 2-D occupancy grid (if loaded),
  ///  * /map/stats (JSON) and a summary on /log.
  void log(FoxgloveVisualizer& viz) const;

  const MapViewSummary& summary() const { return summary_; }

 private:
  MapViewSummary summary_;
  std::vector<MapSessionPath> sessions_;
  std::vector<std::pair<gtsam::Point3, gtsam::Point3>> loops_;
  std::vector<std::pair<gtsam::Point3, float>> points_;
  std::vector<gtsam::Point3> occupied_;
  OccupancyGrid2D grid_;
  double voxel_size_ = 0.0;
};

}  // namespace kestrel
