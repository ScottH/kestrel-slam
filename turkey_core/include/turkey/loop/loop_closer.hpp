// SPDX-License-Identifier: Apache-2.0
//
// turkey/loop/loop_closer.hpp — loop detection, geometric verification and the pose graph.
//
// TUTORIAL NOTE
// -------------
// Theory: docs/theory/08_place_recognition_and_loop_closure.md.  References: [GalvezLopez12],
// [Lepetit09] (EPnP), [Fischler81] (RANSAC), [Kaess12] (iSAM2), [Qin18] (VINS pose graph).
//
// Odometry drifts: every keyframe's error builds on the previous one. When the robot returns to a
// place it has seen, recognizing it gives a constraint that ties "now" to "then" and lets the
// accumulated drift be distributed back over the whole loop. For each keyframe:
//
//   1. Describe it: ORB features on the left image (OpenCV); stereo matches along rectified
//      rows give many of them a 3D position in the keyframe's camera frame.
//   2. Propose (PlaceRecognizer, bag of words): the most similar keyframe that is not in the
//      recent past. The score is NORMALIZED by the query's similarity to its own previous
//      keyframe, so one threshold works in both rich and bland scenes.
//   3. Require temporal consistency: the same place must be proposed for a few consecutive
//      keyframes. A false loop is catastrophic (it bends the whole map); a missed loop only
//      costs a little accuracy — so we err on the side of caution.
//   4. Verify geometrically (OpenCV): match the query's descriptors to the candidate's 3D points
//      and solve PnP with RANSAC. Only many inliers with a consistent pose make a loop. This
//      also measures the relative pose between the two keyframes.
//   5. Optimize the pose graph (GTSAM iSAM2): keyframe poses linked by odometry edges (from the
//      VIO) and loop edges (from step 4; Gaussian — see addLoopConstraint()). The result is the
//      drift correction T_map_odom that is applied to every odometry pose.
//
// Runs in its own thread (live) or inline (offline, deterministic), set by
// `loop_closure.synchronous`. Odometry never waits for it.
//
// Maps across sessions (M6, turkey/map/keyframe_map.hpp). exportMap() turns the keyframes and
// pose graph into a KeyframeMap; loadMap() puts a saved one back before the first keyframe:
// its keyframes enter the place-recognition database and the pose graph (optionally held
// fixed). The new session then runs in its own odometry frame, OUTSIDE the graph, until it
// RELOCALIZES: two verified matches against the map, from different keyframes, must agree on
// map ← odom. Only then are the session's keyframes and odometry edges inserted, already
// transformed into the map frame, and from then on everything works as in a single session.
// Until then mapFromOdom() is meaningless and relocalized() is false.
//
// Lifelong mapping (M7, theory ch. 09): shortly after a verified loop or relocalization, a new
// keyframe checks the 3D points of nearby older keyframes (PersistenceObserver): each point's
// persistence filter learns whether it is still there. Pruned points stop being used for
// verification; a keyframe whose points are mostly gone is "stale" and leaves place
// recognition. On export, pruned points are dropped and keyframes that only repeat an unchanged
// view are stored without features, so the map grows only where the world changed.
//
// Dense map (M8, theory ch. 10): the same keyframes, at their optimized poses, also feed a voxel
// occupancy map (VoxelMap, from the stereo disparity computed once per keyframe), which reports
// appeared/disappeared changes and is rebuilt when loop corrections move it noticeably.

#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <optional>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "turkey/config.hpp"
#include "turkey/loop/keyframe_features.hpp"
#include "turkey/loop/place_recognizer.hpp"
#include "turkey/map/keyframe_map.hpp"
#include "turkey/mapping/persistence_observer.hpp"
#include "turkey/mapping/voxel_map.hpp"
#include "turkey/sensors/stereo_rig.hpp"

namespace gtsam {
class ISAM2;
}

namespace turkey {

/// Keyframe ids in the pose graph and in maps are session × kSessionIdStride + odometry id, so
/// sessions never collide. Without a loaded map the session is 0 and the ids are unchanged.
constexpr int kSessionIdStride = 1000000;

/// What the odometry hands over for each keyframe.
struct KeyframeInput {
  int id = -1;  ///< increasing keyframe id
  double t = 0.0;
  gtsam::Pose3 T_odom_body;  ///< odometry estimate of the body pose
  cv::Mat left, right;       ///< raw 8-bit images
  /// Estimator keyframes since the previous keyframe given here (1: none skipped). With map
  /// keyframes by motion (LoopClosureConfig::map_keyframe_*) one odometry edge stands for
  /// `odometry_span` estimator steps, so its sigmas grow by √span, as chaining them would.
  int odometry_span = 1;
};

/// A verified loop closure.
struct LoopEvent {
  int query_id = -1, match_id = -1;
  double t_query = 0.0, t_match = 0.0;
  gtsam::Pose3 T_match_query;  ///< body pose of the query keyframe in the match's body frame
  int inliers = 0;
  double score = 0.0;  ///< normalized BoW score
  /// Predicted 1σ of the edge (√ of the mean translation / rotation variance), for checking the
  /// covariance against ground truth (tools/analyze_loops.py).
  double sigma_trans = 0.0, sigma_rot = 0.0;
};

class LoopCloser {
 public:
  /// `recognizer` may be null: then only odometry edges are kept (loop detection disabled).
  LoopCloser(const LoopClosureConfig& config, std::shared_ptr<const StereoRig> rig,
             std::unique_ptr<PlaceRecognizer> recognizer,
             const MappingConfig& mapping = MappingConfig());
  ~LoopCloser();

  LoopCloser(const LoopCloser&) = delete;
  LoopCloser& operator=(const LoopCloser&) = delete;

  /// Queues (threaded) or processes (synchronous) one keyframe.
  void addKeyframe(KeyframeInput keyframe);

  /// Blocks until all queued keyframes are processed.
  void waitUntilIdle();

  /// Drift correction: map ← odometry. Identity until the first loop closure (or, with a loaded
  /// map, meaningless until relocalized()).
  gtsam::Pose3 mapFromOdom() const;
  std::vector<LoopEvent> loops() const;

  /// Where the time of one keyframe went (milliseconds, wall clock). `disparity` (the dense
  /// stereo shared by persistence and the voxel map) is not included in those two.
  struct KeyframeTiming {
    double t = 0.0;  ///< keyframe time
    int id = -1;     ///< keyframe id
    /// With the loop closer on its own thread, the voxel map has one too (theory ch. 10 §8.3):
    /// `disparity`, `voxels` and `rebuild` of a keyframe were then spent there, in parallel, and
    /// `total` is the loop-closure thread's own time only.
    double describe = 0, graph = 0, detect = 0, disparity = 0, persistence = 0, voxels = 0,
           rebuild = 0, map_points = 0, total = 0;
  };
  /// One entry per processed keyframe (profiling, M10).
  std::vector<KeyframeTiming> keyframeTimings() const;
  /// Sliced-rebuild time the voxel thread spent while it had no scan to integrate [s].
  double voxelIdleRebuildSeconds() const;
  /// Voxel integration time by stage, summed over every live scan (not rebuilds), as JSON
  /// (thread-safe).
  std::string voxelTimingJson() const;
  /// Optimized keyframe poses in the map frame: (keyframe id, time, pose). By default only the
  /// current session's keyframes (those already in the graph).
  std::vector<std::tuple<int, double, gtsam::Pose3>> keyframePoses(bool include_map = false) const;

  // --- maps across sessions (M6) -------------------------------------------------------------

  /// Loads a saved map. Call before the first keyframe. `fixed`: hold the map's poses (localize
  /// in it) instead of letting the new session refine it.
  void loadMap(const KeyframeMap& map, bool fixed);
  /// The map as it stands (call when idle, e.g. after waitUntilIdle()). Includes the current
  /// session if it is in the graph (always without a loaded map; after relocalization with one).
  KeyframeMap exportMap(const std::string& session_name) const;
  bool hasMap() const { return map_loaded_; }
  /// Localization only (MappingConfig::localization_only) in a loaded map: the map is frozen.
  bool frozen() const { return map_loaded_ && mapping_.localization_only; }
  /// True when map ← odom is valid: always without a loaded map, after relocalization with one.
  bool relocalized() const;
  /// Sensor time at which the session relocalized (negative if it has not).
  double relocalizationTime() const;
  int session() const { return session_; }

  // --- lifelong mapping (M7) ------------------------------------------------------------------

  /// Totals of all persistence observations so far.
  PersistenceStats persistenceStats() const;
  /// Map points alive / pruned so far, over all keyframes in memory (for reports).
  void pointCounts(int* alive, int* pruned) const;

  /// Map points for visualization (map frame, persistence posterior), refreshed every ~2 s.
  struct MapPoint {
    gtsam::Point3 p;
    float persistence;
  };
  std::vector<MapPoint> mapPoints() const;

  // --- dense voxel map (M8) ---------------------------------------------------------------------

  struct VoxelSnapshot {
    std::vector<gtsam::Point3> occupied;
    OccupancyGrid2D grid;
    std::vector<ChangeEvent> events;  ///< confirmed since the previous snapshot
    double voxel_size = 0.05, integration_ms = 0.0;
    std::size_t scans = 0;
    int appeared = 0, disappeared = 0, rebuilds = 0;
    VoxelMap::Timing timing;        ///< of the last integration
    VoxelMap::Timing timing_total;  ///< summed over all integrations (not rebuilds)
    std::size_t tracked_voxels = 0, stored_points = 0, tree_bytes = 0;
    double last_rebuild_s = 0.0;
    std::vector<double> integration_history_ms;  ///< every integration so far
  };
  bool hasVoxels() const { return voxels_ != nullptr; }
  /// Current voxel map, grid and the change events since the last call (thread-safe).
  VoxelSnapshot voxelSnapshot();
  /// Final rebuild at the corrected poses (call when idle, e.g. at the end of a run).
  void finalizeVoxels();
  void saveVoxels(const std::string& path) const;
  void loadVoxels(const std::string& path);  ///< before the first keyframe

  // --- building blocks, public for tests and tools
  // ------------------------------------------------

  /// ORB features with stereo depth for one stereo pair.
  KeyframeFeatures describe(const cv::Mat& left, const cv::Mat& right) const;

  /// Relative pose of `query` w.r.t. `match` (rectified-camera frames: T_match_query) by matching
  /// query descriptors to match's 3D points and PnP-RANSAC. Returns the number of inliers (0 on
  /// failure).
  /// `covariance` (optional): of the BODY-frame relative pose T_mb_qb, 6×6 [rotation,
  /// translation] in GTSAM's tangent space, from the PnP inliers (see LoopClosureConfig).
  int verify(const KeyframeFeatures& match, const KeyframeFeatures& query,
             gtsam::Pose3* T_matchcam_querycam, gtsam::Matrix6* covariance = nullptr) const;

  /// Adds a loop constraint between two known keyframes and re-optimizes (also used by tests).
  /// Returns false if the pose graph rejected it as inconsistent (see loop_max_chi2).
  bool addLoopConstraint(int match_id, int query_id, const gtsam::Pose3& T_match_query,
                         gtsam::SharedNoiseModel noise = nullptr);  ///< null: fixed sigmas
  /// The noise model of a loop / relocalization edge (PnP covariance + floor, or fixed sigmas).
  gtsam::SharedNoiseModel loopNoise(const std::optional<gtsam::Matrix6>& covariance,
                                    double length_m = 0.0) const;
  /// Holds a keyframe's roll/pitch to the VIO's gravity direction (attitude_sigma).
  void addAttitude(gtsam::NonlinearFactorGraph* graph, int id,
                   const gtsam::Pose3& T_odom_body) const;

 private:
  struct Record {
    int id;
    int session;
    double t;
    gtsam::Pose3 T_odom_body;
    KeyframeFeatures features;
    PointStates states;     ///< persistence of each point (M7)
    bool stale = false;     ///< most points gone: not used for place recognition
    bool changed = false;   ///< its view of the map had many misses (keep it in the map)
    int odometry_span = 1;  ///< KeyframeInput::odometry_span
  };

  void process(KeyframeInput keyframe);
  void detectLoop(const Record& record, int previous_id);
  /// Keyframes near the query's optimized pose (local loop search), or nullopt for a global
  /// search (off, not yet in the map, or every local_search_global_every-th query).
  std::optional<std::unordered_set<int>> localCandidates(int id);
  int queries_since_global_ = 0;
  /// `disparity()` computes Q's dense disparity on first use (shared with integrateScan()).
  void updatePersistence(int id, const cv::Mat& left, const std::function<cv::Mat()>& disparity);
  /// Voxel integration is due for this keyframe (period / motion gate; updates its state).
  bool voxelScanDue(double t, const gtsam::Pose3& T_odom_body);
  /// Integrates keyframe `id`'s scan at its current optimized pose.
  void integrateScan(int id, double t, const std::function<cv::Mat()>& disparity);
  /// The voxel thread (threaded mode): integrates queued scans, advances sliced rebuilds while
  /// idle.
  void voxelLoop();
  /// Rebuilds the voxel map if loop corrections moved integrated keyframes enough.
  void maybeRebuildVoxels(double t, bool force);
  /// Advances a sliced voxel rebuild by voxel_rebuild_scans_per_keyframe scans (per keyframe).
  void stepVoxelRebuild();
  void refreshMapPoints(double t);
  void addOdometryNode(const Record& record);
  MapEdge odometryEdge(const Record& from, const Record& to) const;
  /// Relocalization step for a verified candidate in the loaded map (see class comment).
  void tryRelocalize(const Record& query, int match_id, double score);
  bool inGraph() const { return !map_loaded_ || relocalized_; }
  void optimize(int iterations);
  void workerLoop();

  LoopClosureConfig config_;
  MappingConfig mapping_;
  std::shared_ptr<const StereoRig> rig_;
  std::unique_ptr<PersistenceObserver> observer_;
  double last_verified_t_ = -1.0;      ///< time of the last accepted loop / relocalization
  double last_persistence_t_ = -1e18;  ///< time of the last persistence observation step
  std::unique_ptr<VoxelMap> voxels_;
  mutable std::mutex voxel_mutex_;  ///< guards voxels_, events_, rebuilds_
  std::vector<ChangeEvent> events_;
  int rebuilds_ = 0;
  double last_rebuild_s_ = 0.0;
  std::chrono::steady_clock::time_point rebuild_started_;
  std::vector<double> integration_ms_;           ///< guarded by voxel_mutex_
  std::optional<gtsam::Pose3> last_voxel_pose_;  ///< odom pose of the last integrated scan
  double last_voxel_t_ = -1e18, last_rebuild_check_t_ = -1e18, last_points_t_ = -1e18;
  std::vector<MapPoint> map_points_;  ///< guarded by state_mutex_
  std::unique_ptr<PlaceRecognizer> recognizer_;
  std::unique_ptr<gtsam::ISAM2> isam_;

  // Only the processing thread touches these (no lock needed).
  std::map<int, Record> records_;
  int last_id_ = -1;
  int consistent_count_ = 0;
  int last_candidate_ = -1;
  bool map_loaded_ = false;
  int session_ = 0, id_offset_ = 0;
  KeyframeMap loaded_;            ///< metadata (sessions) of the loaded map
  std::vector<MapEdge> edges_;    ///< every edge in the pose graph (saved with the map)
  std::vector<MapEdge> pending_;  ///< odometry edges of the session before relocalization
  struct Hypothesis {
    int query_id, match_id, inliers;
    double t, score;
    gtsam::Pose3 T_match_query, T_map_odom;
    std::optional<gtsam::Matrix6> covariance;
  };
  std::deque<Hypothesis> hypotheses_;

  // Results read by other threads, guarded by state_mutex_ (held only briefly, so the odometry
  // thread calling mapFromOdom() never waits for an optimization).
  mutable std::mutex state_mutex_;
  std::map<int, gtsam::Pose3> optimized_;  // keyframe id → map pose
  std::map<int, double> times_;            // keyframe id → time
  std::vector<LoopEvent> loops_;
  std::vector<KeyframeTiming> timings_;       ///< guarded by state_mutex_
  int points_alive_ = 0, points_pruned_ = 0;  ///< guarded by state_mutex_ (from records_)
  /// Recounts points_alive_ / points_pruned_ from records_ (processing thread).
  void countPoints();
  gtsam::Pose3 T_map_odom_;
  bool relocalized_ = false;
  double relocalization_t_ = -1.0;
  PersistenceStats persistence_stats_;

  // Worker thread and its queue, guarded by queue_mutex_.
  std::mutex queue_mutex_;
  std::deque<KeyframeInput> queue_;
  std::condition_variable queue_cv_, idle_cv_;
  bool busy_ = false, stop_ = false;
  std::thread worker_;
  // Voxel thread and its queue (threaded mode), guarded by voxel_queue_mutex_.
  struct VoxelJob {
    int id = -1;
    double t = 0.0;
    cv::Mat left, right;
  };
  std::mutex voxel_queue_mutex_;
  std::deque<VoxelJob> voxel_queue_;
  std::condition_variable voxel_cv_, voxel_idle_cv_;
  bool voxel_busy_ = false, voxel_stop_ = false;
  std::thread voxel_worker_;
  /// Voxel-thread time per keyframe id (merged into keyframeTimings()), and rebuild time spent
  /// while it had no scan to integrate; guarded by state_mutex_.
  std::unordered_map<int, KeyframeTiming> voxel_timings_;
  double voxel_idle_rebuild_ms_ = 0.0;
};

}  // namespace turkey
