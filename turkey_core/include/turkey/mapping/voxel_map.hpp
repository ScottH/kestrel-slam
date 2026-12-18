// SPDX-License-Identifier: Apache-2.0
//
// turkey/mapping/voxel_map.hpp — dense occupancy map with change detection.
//
// TUTORIAL NOTE
// -------------
// Theory: docs/theory/10_volumetric_mapping.md.  References: [Hornung13] (OctoMap),
// [Amanatides87] (ray traversal), [Thrun05] ch. 9 (occupancy grids).
//
// The sparse feature map localizes; a planner needs to know which SPACE is free. Each depth pixel
// is a ray: the voxels it passes through were seen free, the voxel it ends in is occupied.
//
// OctoMap (packaged by Ubuntu, used across ROS) does the heavy lifting:
//   * log-odds occupancy per voxel with CLAMPING (§3): no history makes a voxel more than 97 %
//     sure, so a removed pallet's voxels flip to free after ~10 rays instead of never,
//   * ray casting (3-D DDA, §4) with per-scan de-duplication: computeUpdate() returns the sets of
//     voxel keys a scan saw free and occupied, each once,
//   * an octree (§5): memory grows with the observed volume, the map has no fixed extent,
//   * binary files, so the voxel map is kept with the keyframe map across sessions.
// Turkey adds the policy:
//   * HYSTERESIS + DWELL (§6): a voxel's confirmed state changes only when its log-odds crosses
//     a threshold well away from 0.5 (p > occupied_threshold, p < free_threshold) and STAYS there
//     for `change_dwell_s` and ≥ 3 scans. Confirmed FREE→OCCUPIED is an "appeared" event,
//     OCCUPIED→FREE "disappeared"; UNKNOWN→anything is exploration, not change. A person walking
//     through for half a second is not a change.
//   * a NEIGHBOURHOOD test (§6.1): a surface that moved by a few centimetres (stereo depth noise,
//     cross-session pose error) has not changed. "Appeared" needs no established surface within
//     `change_neighborhood_m`; "disappeared" waits until no occupied voxel is left there. On real
//     data, without it, every wall produced sheets of false changes between sessions.
//   * the 2-D grid for Nav2 (§7): columns of the height band above an estimated floor,
//   * rebuilding after large loop corrections (§8): every integrated scan is kept as a small
//     cloud in its camera frame and re-integrated at the corrected poses.
//
// Bounded memory and time (M10, found by the memory/latency metrics): change-detection state is
// kept only for voxels whose class CHANGED recently, not for every voxel a ray ever crossed
// (that was ~75 % of Turkey's memory, growing ~700 MB/min on EuRoC); steady voxels take their
// confirmed state from the octree itself. OctoMap prunes identical (clamped) free space into
// large nodes, inner nodes are refreshed periodically instead of after every scan (that walk
// grew with the map), and scans are reduced to one point per half-voxel before integration and
// storage.

#pragma once

#include <gtsam/geometry/Pose3.h>
#include <octomap/OcTreeKey.h>

#include <cstdint>
#include <memory>
#include <opencv2/core.hpp>
#include <string>
#include <unordered_map>
#include <vector>

#include "turkey/config.hpp"
#include "turkey/sensors/stereo_rig.hpp"

namespace octomap {
class OcTree;
}

namespace turkey {

struct ChangeEvent {
  double t = 0.0;
  gtsam::Point3 center;   ///< voxel centre, map frame
  bool appeared = false;  ///< true: free → occupied; false: occupied → free
};

/// The ROS nav_msgs/OccupancyGrid convention: −1 unknown, 0 free, 100 occupied; row-major, row = y.
struct OccupancyGrid2D {
  double resolution = 0.05;
  double origin_x = 0.0, origin_y = 0.0;  ///< map-frame position of cell (0, 0)'s corner
  int width = 0, height = 0;
  double floor_z = 0.0;  ///< floor height the band was measured from
  std::vector<int8_t> cells;
  int at(int x, int y) const { return cells[static_cast<std::size_t>(y) * width + x]; }
};

class VoxelMap {
 public:
  explicit VoxelMap(const MappingConfig& config);
  ~VoxelMap();
  VoxelMap(const VoxelMap&) = delete;
  VoxelMap& operator=(const VoxelMap&) = delete;

  /// 3-D points (rectified left camera frame) from a rectified disparity image: every `step`-th
  /// pixel, without "flying pixels" at depth discontinuities and closer than 0.3 m.
  static std::vector<cv::Point3f> cloudFromDisparity(const cv::Mat& disparity, const StereoRig& rig,
                                                     int step);

  /// Integrates one scan (points in the camera frame, camera pose in the map frame) at time t.
  /// Returns the change events this scan confirmed. `record`: keep the cloud for rebuild().
  std::vector<ChangeEvent> integrate(double t, const gtsam::Pose3& T_map_cam,
                                     const std::vector<cv::Point3f>& points_cam, int scan_id = -1);

  /// Re-integrates every recorded scan at new camera poses (scan id → pose); scans without a
  /// pose keep their old one. Confirmed states are re-derived without emitting events.
  void rebuild(const std::vector<std::pair<int, gtsam::Pose3>>& poses);
  /// The same, sliced: beginRebuild() starts a fresh map at the new poses; each rebuildStep()
  /// re-integrates up to `max_scans` stored scans into it (scans integrated meanwhile included)
  /// and returns true once it has caught up and replaced the current map. Until then the current
  /// map keeps serving queries, integration and change detection.
  void beginRebuild(const std::vector<std::pair<int, gtsam::Pose3>>& poses);
  bool rebuildStep(int max_scans);
  bool rebuilding() const { return next_ != nullptr; }
  /// During a sliced rebuild: how far `poses` are from the poses it is rebuilding at (largest
  /// translation [m] and rotation [rad]); a newer loop correction may have made it stale.
  void rebuildTargetChange(const std::vector<std::pair<int, gtsam::Pose3>>& poses,
                           double* translation, double* rotation) const;
  /// Largest change between the poses a scan was integrated with and `poses` [m, rad].
  void poseChange(const std::vector<std::pair<int, gtsam::Pose3>>& poses, double* translation,
                  double* rotation) const;

  /// 2-D occupancy grid of the height band [floor + grid_min_height_m, floor + grid_max_height_m].
  OccupancyGrid2D projectGrid() const;
  /// Centres of all voxels currently classified occupied (p > occupied_threshold).
  std::vector<gtsam::Point3> occupiedVoxels() const;
  /// Floor height: the top of the floor slab (busiest low layer, plus the noise above it).
  double estimateFloor() const;

  void save(const std::string& path) const;  ///< OctoMap .ot (full log-odds)
  void load(const std::string& path);        ///< replaces the map; confirmed states from occupancy

  double resolution() const { return config_.voxel_size_m; }
  std::size_t scans() const { return scans_.size(); }
  double lastIntegrationMs() const { return last_ms_; }

  /// Where the last integration's time went, and how big the bookkeeping is.
  struct Timing {
    double rays_ms = 0, update_ms = 0, changes_ms = 0, maintenance_ms = 0;
    std::size_t points = 0, endpoints = 0, free_cells = 0;
  };
  const Timing& lastTiming() const { return timing_; }
  /// Sums over all integrations (divide by scans() for means).
  const Timing& totalTiming() const { return total_; }
  /// Voxels with change-detection state (only those whose class changed recently).
  std::size_t trackedVoxels() const;
  /// Points kept for rebuilds, over all stored scans.
  std::size_t storedPoints() const;
  /// Octree nodes (after pruning) and the octree's memory [bytes] as of the last maintain().
  std::size_t treeNodes() const;
  std::size_t treeBytes() const;

  /// One point per cell of size `cell` (the first): a depth image has many pixels per voxel far
  /// away; integration keys endpoints by voxel anyway, so the duplicates only cost time and memory.
  static std::vector<cv::Point3f> reduceCloud(const std::vector<cv::Point3f>& points, double cell);
  int appeared() const { return appeared_; }
  int disappeared() const { return disappeared_; }

 private:
  /// A stored scan for rebuild(): points in millimetres (int16, ±32 m; farther points keep
  /// their direction at 32 m, which is all free-space clearing beyond the range limit needs).
  /// Half the memory of floats, ~1 mm quantization against centimetre voxels.
  struct Scan {
    int id;
    gtsam::Pose3 T_map_cam;
    std::vector<cv::Vec3s> points_mm;
    std::vector<cv::Point3f> points() const;
  };
  std::vector<ChangeEvent> apply(double t, const gtsam::Pose3& T_map_cam,
                                 const std::vector<cv::Point3f>& points, bool events);
  bool nearSurface(const octomap::OcTreeKey& key, double t, bool established) const;
  /// Refreshes inner nodes and prunes identical children (every few scans, and before saving).
  void maintain();
  /// Incremental index of the served map, so occupiedVoxels() / projectGrid() do not walk the
  /// whole octree (they run under the loop closer's voxel lock, for every map publish: walking a
  /// large office map took seconds and stalled the loop closer). Kept up to date from apply()'s
  /// before / after classes; rebuilt by reindex() after load() and a rebuild.
  void indexTouch(const octomap::OcTreeKey& key, int before, int now);
  void reindex();

  MappingConfig config_;
  std::unique_ptr<octomap::OcTree> tree_;
  struct Track;
  struct Tracks;
  std::unique_ptr<Tracks> tracks_;
  std::vector<Scan> scans_;
  octomap::KeySet pending_;  ///< confirmed free, "disappeared" not reported yet
  double last_ms_ = 0.0;
  Timing timing_, total_;
  // Per-scan key buffers, REUSED across scans (packed 48-bit keys, sorted + unique): one heap
  // allocation per key in hash sets fragmented the heap (MH_04: 865 MB freed but kept by malloc).
  static constexpr std::size_t kRayChunks = 8;
  std::vector<uint64_t> ray_free_[kRayChunks], ray_occupied_[kRayChunks], merged_free_,
      merged_occupied_;
  int scans_since_maintenance_ = 0;
  std::unique_ptr<octomap::OcTree> next_;  ///< map being rebuilt (sliced), null when idle
  std::size_t next_pos_ = 0;               ///< next stored scan to re-integrate into next_
  std::unordered_map<int, gtsam::Pose3> next_poses_;
  int appeared_ = 0, disappeared_ = 0;
  std::size_t tree_bytes_ = 0;  ///< treeBytes(), refreshed at maintain() / load()
  struct Index;                 // see indexTouch()
  std::unique_ptr<Index> index_;
  bool indexing_ = true;  ///< false while apply() writes the map being rebuilt
};

/// Writes the grid in the ROS map_server format (`<stem>.pgm` + `<stem>.yaml`), which Nav2 loads.
void saveMapServerGrid(const OccupancyGrid2D& grid, const std::string& stem);

}  // namespace turkey
