// SPDX-License-Identifier: Apache-2.0
//
// turkey/config.hpp — every tunable parameter of the system, in one typed structure.
//
// TUTORIAL NOTE
// -------------
// SLAM systems have a lot of knobs. Two failure modes are common:
//   1. parameters scattered as magic numbers through the code, and
//   2. untyped key/value lookups (`cfg["max_feat"]`) that silently fall back on typos.
// We avoid both: all parameters live in plain structs with *documented defaults*, the YAML loader
// fills them in, and `validate()` rejects inconsistent values up-front with a readable message.
//
// The same YAML file is used by the offline tools (run_euroc, ...) and by the ROS 2 node, so a
// configuration that was tuned on a dataset is exactly the one that runs on the robot.
//
// Conventions used throughout Turkey:
//   * Frames:  W = world (gravity-aligned, z up), B = body = IMU frame, C = camera (optical:
//              x right, y down, z forward).  `T_a_b` maps points from frame b into frame a:
//              p_a = T_a_b * p_b.  So `T_imu_left` maps left-camera points into the IMU frame.
//   * Units:   SI everywhere (m, s, rad, m/s^2, rad/s); pixels for image quantities.

#pragma once

#include <Eigen/Core>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace turkey {

/// Thrown when a configuration file cannot be read or contains invalid values.
class ConfigError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

/// Intrinsics of a single camera.
struct CameraIntrinsics {
  /// Focal lengths and principal point in pixels: [fx, fy, cx, cy].
  double fx = 430.0, fy = 430.0, cx = 424.0, cy = 240.0;
  /// Distortion coefficients. For "pinhole-radtan": [k1, k2, p1, p2] (optionally k3).
  /// For "pinhole-equidistant" (fisheye): [k1, k2, k3, k4].
  std::vector<double> distortion{0.0, 0.0, 0.0, 0.0};
};

/// The stereo camera rig. Defaults are *nominal* Gemini 335L(g) values at 848x480 — replace them
/// with a real calibration (see docs/hardware/gemini_335lg.md) or let the ROS node read them from
/// the driver's camera_info / TF.
struct CameraConfig {
  std::string model = "pinhole-radtan";  ///< "pinhole-radtan" or "pinhole-equidistant"
  int width = 848;
  int height = 480;
  double rate_hz = 30.0;
  CameraIntrinsics left;
  CameraIntrinsics right;
  /// Camera → IMU extrinsics (4x4 homogeneous). Nominal: identity rotation, left camera at the IMU,
  /// right camera 95 mm to the right (the Gemini 335L stereo baseline).
  Eigen::Matrix4d T_imu_left = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d T_imu_right = [] {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(0, 3) = 0.095;
    return T;
  }();
  /// Time offset t_imu = t_cam + time_offset_s (the 335L syncs IMU and cameras in hardware, so ~0).
  double time_offset_s = 0.0;
};

/// Continuous-time IMU noise model (units as in Kalibr's imu.yaml).
struct ImuConfig {
  double accel_noise_density = 0.08;  ///< σ_a   [m/s^2/√Hz]
  double gyro_noise_density = 0.004;  ///< σ_g   [rad/s/√Hz]
  double accel_random_walk = 0.002;   ///< σ_ba  [m/s^3/√Hz]
  double gyro_random_walk = 4.0e-5;   ///< σ_bg  [rad/s^2/√Hz]
  double gravity_magnitude = 9.81;    ///< [m/s^2]
  double rate_hz = 200.0;
};

/// Visual front-end (feature detection and tracking).
struct FrontendConfig {
  int max_features = 200;            ///< target number of tracked features per frame
  int min_feature_distance_px = 25;  ///< minimum spacing between corners (uniform coverage)
  int klt_window_px = 21;            ///< Lucas–Kanade window size
  int klt_pyramid_levels = 3;
  double klt_fb_threshold_px = 0.5;  ///< forward–backward consistency threshold
  double ransac_threshold_px = 1.0;  ///< fundamental-matrix RANSAC threshold
  double stereo_epipolar_threshold_px = 2.0;
  bool use_clahe = true;              ///< contrast-limited histogram equalization (helps IR images)
  bool gyro_aided_prediction = true;  ///< predict feature motion from gyro rotation
  /// Find new corners on the half-resolution pyramid level, then refine them at full resolution
  /// (cornerSubPix). ~4× less work for the corner response (docs/performance.md).
  bool detect_half_resolution = false;
};

/// Sliding-window visual-inertial estimator.
struct EstimatorConfig {
  double smoother_lag_s = 2.0;  ///< length of the fixed-lag smoothing window
  /// Run the estimator on its own thread while the front end tracks the next frame. The
  /// estimator's feedback (gyro bias, outlier tracks, dynamic heat) then reaches the front end
  /// one frame later; still deterministic. Pays off when frames queue up (slow CPUs, replays).
  bool pipelined = false;
  double keyframe_interval_s = 0.1;   ///< a frame becomes a keyframe this long after the last one
  int min_keyframe_tracks = 40;       ///< ... or earlier, when fewer stereo tracks than this remain
  double observation_sigma_px = 1.0;  ///< stereo/mono reprojection noise std-dev
  double robust_kernel_k = 1.5;       ///< Huber threshold, in units of observation_sigma_px
  double outlier_reprojection_px = 4.0;  ///< error after a solve that marks a landmark as outlier
  double gate_reprojection_px = 12.0;    ///< max error vs. the IMU-predicted projection to accept
                                         ///< an observation (larger: the track jumped)
  double min_depth_m = 0.2;              ///< stereo points closer than this are not used
  double max_depth_m = 15.0;             ///< ... nor farther (depth uncertainty grows with z²)
  double init_static_window_s = 0.5;     ///< IMU history averaged for the static start
  double init_velocity_sigma = 0.1;      ///< prior on the start velocity [m/s] (static start)
  double init_accel_bias_sigma = 0.1;    ///< prior on the start accelerometer bias [m/s²]
  double init_gyro_bias_sigma = 0.01;    ///< prior on the start gyro bias [rad/s]
  /// The weak (5 m) safety prior on each new landmark: RELATIVE to the keyframe that first saw
  /// it (true), or in the world frame (false, the M3–M9 behaviour). World-frame priors add up to
  /// absolute position/yaw information VIO does not have: the covariance became overconfident.
  bool landmark_prior_relative = true;

  // Standstill (theory ch. 06 §8.1; SLAM Handbook §II.1.3). A robot stops often. While both the
  // IMU and the image say "still", keyframes come only every `standstill_keyframe_interval_s`,
  // each with a zero-velocity prior and a no-motion factor to the previous keyframe (ZUPT: the
  // biases become observable, and a person walking past cannot drag the estimate), and between
  // keyframes the pose is held instead of integrating IMU noise.
  bool standstill_enable = true;
  double standstill_window_s = 0.3;  ///< IMU history judged for stillness
  /// Median feature motion since the last keyframe [px] to ENTER standstill (for
  /// `standstill_enter_frames` frames in a row) and to STAY in it. The hysteresis keeps pixel
  /// noise from toggling the state: a flickering detector suppressed keyframes in bursts, the
  /// gaps loosened the moving-object gates, and a passer-by dragged the estimate (test).
  double standstill_parallax_px = 1.5;
  double standstill_exit_parallax_px = 3.0;
  int standstill_enter_frames = 3;
  double standstill_gyro_rad_s = 0.005;  ///< bias-corrected mean rotation rate allowed
  double standstill_keyframe_interval_s = 1.0;
  double zero_velocity_sigma = 0.01;       ///< [m/s]
  double zero_motion_sigma_rot = 0.001;    ///< [rad] between consecutive still keyframes
  double zero_motion_sigma_trans = 0.002;  ///< [m]
  /// Keyframes by new information while moving: a keyframe is deferred while the median feature
  /// motion since the last one is below this [px], up to `keyframe_max_interval_s`. 0: off (time
  /// interval only).
  double keyframe_min_parallax_px = 3.0;
  double keyframe_max_interval_s = 0.3;
  /// ... but never while the scene moves: if the last keyframe flagged at least this many moving
  /// / outlier features (M4), keyframes stay on the clock. Sparse keyframes loosen the
  /// moving-object gates; a passer-by during a slow-down then dragged the estimate (test).
  int keyframe_defer_max_outliers = 3;
};

/// Short-term dynamic-object handling.
/// Theory: docs/theory/07_dynamic_objects.md. `enable: false` gives the plain M3 behaviour
/// (per-observation gates only), which is what the ablation compares against.
struct DynamicConfig {
  bool enable = true;
  int grid_rows = 6;  ///< resolution of the "dynamic heat" grid (raw left image)
  int grid_cols = 8;
  double heat_decay = 0.8;           ///< per-keyframe decay of the heat map
  double heat_mask_threshold = 0.5;  ///< cells above this block new features
  /// When landmarks are flagged, also remove the factors they contributed EARLIER in the window
  /// (in the next keyframe's update), so a mover stops pulling on the solution instead of until
  /// it is marginalized. Only when at least remove_min_flagged landmarks are flagged at the same
  /// keyframe. Measured (theory ch. 07 §3.2, averaged over 3 start frames × 8 sequences): VIO
  /// ATE 8.9 cm without M4, 8.2 cm M4 without removal, 8.1 cm with removal (K = 1), 8.8 cm
  /// with K = 5; on movers K = 1 is clearly best (simulated walker 1.08× the oracle vs 1.34×
  /// without removal). An immediate extra re-solve was also tried and made results worse.
  bool remove_flagged_factors = true;
  int remove_min_flagged = 1;
  /// A new landmark is confirmed only by a keyframe at least this long after its first
  /// sighting. Across one frame (33-50 ms) an object moving at walking speed still fits the
  /// IMU prediction; after ~0.1 s it no longer does, so it never enters the graph.
  double min_confirmation_s = 0.09;
  /// Avalanche guard: if one solve would flag more than this fraction of a keyframe's
  /// observations, the SOLUTION is suspect (pulled by a large mover), not the world. Nothing is
  /// flagged then, because flagging the majority would hand the estimator to the mover.
  double max_flag_fraction = 0.5;
};

/// Place recognition and loop closure.
struct LoopClosureConfig {
  bool enable = true;
  std::string vocabulary_path;  ///< empty → loop closure disabled with a warning
  int orb_features = 1000;
  /// Minimum NORMALIZED similarity: score(query, candidate) / score(query, previous keyframe).
  /// Normalizing by how similar the query is to its own neighbour makes one threshold work in
  /// both texture-rich and bland scenes (as in DBoW2's loop detector).
  double min_bow_score = 0.3;
  int min_inliers = 80;  ///< PnP-RANSAC inliers to accept a loop (TUM-VI room2: wrong loops
                         ///< had 29–46 inliers, good ones a median of 262; tools/analyze_loops.py)
  double exclude_recent_s = 20.0;    ///< don't match against the immediate past [s]
  int temporal_consistency = 2;      ///< consecutive consistent detections required
  double ratio_test = 0.8;           ///< descriptor matching: best/second-best distance ratio
  double pnp_reprojection_px = 3.0;  ///< PnP-RANSAC inlier threshold
  bool synchronous = false;          ///< process keyframes inline (offline runs: deterministic)
  /// Pose-graph odometry edge noise between consecutive keyframes (~0.1 s apart). Stiff on
  /// purpose: VIO is mm-accurate over such short steps, and a stiff graph makes imprecise loops
  /// stand out in the consistency check (loose 5e-3/1e-2: 0 loops rejected; these values cut
  /// MH_01 online ATE 8.7 → 5.0 cm and room6 final 2.9 → 2.4 cm).
  double odometry_sigma_rot = 0.001;    ///< [rad]
  double odometry_sigma_trans = 0.002;  ///< [m]
  double loop_sigma_rot = 0.02;         ///< loop edge noise [rad] (Gaussian, see LoopCloser)
  double loop_sigma_trans = 0.05;       ///< [m] (used when loop_covariance_from_pnp is off)
  /// Loop / relocalization edge covariance from the PnP solution itself (M10): each inlier adds
  /// JᵀWJ, W from `loop_pixel_sigma` and the stereo depth uncertainty of its 3D point (grows with
  /// z²): a loop resting on few or distant points is uncertain, so the χ² check below can see
  /// that it does not fit. Plus a floor for what the model leaves out (calibration, time offset).
  bool loop_covariance_from_pnp = true;
  double loop_pixel_sigma = 1.0;          ///< [px] keypoint noise
  double loop_disparity_sigma = 0.5;      ///< [px] stereo disparity noise of the 3D points
  double loop_sigma_floor_rot = 0.002;    ///< [rad] added in quadrature
  double loop_sigma_floor_trans = 0.005;  ///< [m]
  /// Translation σ added per metre of loop length (the relative pose's distance). Fitted on 2950
  /// loops of TUM-VI + EuRoC against ground truth: per-point noise alone predicted errors too small
  /// by a factor growing with the loop length (|e|/σ 1.8 → 3.0 from < 0.5 m to 2–5 m), the sign of
  /// a small scale / calibration error. With 2 %: median |e|/σ 1.53 (a consistent 3-D Gaussian:
  /// 1.54), see docs/benchmarks.md.
  double loop_sigma_per_meter = 0.02;
  /// A loop whose predicted translation σ exceeds this is not used: it adds little information
  /// and most imprecise loops are among them (TUM-VI + EuRoC: a 4 cm cap keeps 96 % of the
  /// correct loops and drops 25 of 30 loops that were off by > 0.2 m; docs/benchmarks.md).
  double loop_max_sigma_trans = 0.04;
  /// Roll and pitch of every keyframe are held to the VIO's gravity direction (GTSAM
  /// Pose3AttitudeFactor, σ in rad): loops correct position and yaw, the drift VIO has, but do
  /// not tilt the map (a 6-DoF graph did: EuRoC MH_02, 4-DoF ATE SLAM 7.5 cm vs. VIO 5.3 cm).
  /// 0: off.
  double attitude_sigma = 0.005;
  /// A loop whose edge still has chi² above this after optimization is removed again
  /// (22.5 = 99.9 % quantile of chi² with 6 degrees of freedom).
  double loop_max_chi2 = 22.5;
  /// Relocalization in a loaded map (M6): two verified matches from different keyframes must
  /// agree on map ← odom within these bounds before the session joins the map. A wrong
  /// relocalization would put the robot in the wrong place with full confidence.
  double reloc_agreement_m = 0.3;
  double reloc_agreement_deg = 3.0;
  /// ... and be at least this far apart in time, so their agreement also checks the odometry in
  /// between. Two matches 0.1 s apart see nearly the same image and agree almost by
  /// construction: on TUM-VI room5 started mid-motion (unconverged, tilted VIO) that accepted a
  /// relocalization 15° off, which the fixed map then could not undo.
  double reloc_min_separation_s = 1.0;
  /// Map keyframes by motion (M10): of the estimator's keyframes (which run on a clock, as the
  /// IMU preintegration and the smoother window need), only those that moved at least
  /// `map_keyframe_min_distance_m` OR turned at least `map_keyframe_min_angle_deg` since the last
  /// map keyframe go to loop closure, the persistence filters and the voxel map. Also always:
  /// after `map_keyframe_max_interval_s`, when fewer than `estimator.min_keyframe_tracks` stereo
  /// tracks remain, after an estimator reset, and while a loaded map is not yet relocalized
  /// (every candidate helps). 0 / 0: every estimator keyframe (the previous behaviour).
  double map_keyframe_min_distance_m = 0.0;
  double map_keyframe_min_angle_deg = 0.0;
  double map_keyframe_max_interval_s = 2.0;
  /// Local loop search (M10): once the session is in the map (always without a loaded map;
  /// after relocalization with one), place recognition only considers keyframes whose
  /// optimized pose is within `local_search_radius_m` of the query's and whose camera looks
  /// within `local_search_max_angle_deg` of the same direction. Every
  /// `local_search_global_every`-th keyframe searches the whole map, so a pose that is wrong by
  /// more than the radius (or a missed loop far away) is still found. 0: global search always.
  double local_search_radius_m = 0.0;
  double local_search_max_angle_deg = 90.0;
  int local_search_global_every = 10;
};

/// Lifelong map management and the dense voxel map.
struct MappingConfig {
  /// Localization only (with a loaded map): the map is frozen. New keyframes are localized
  /// against the map's keyframes (relocalization, then map-relative loop edges with the map's
  /// poses held fixed) but never become part of it: no voxel integration, persistence updates,
  /// map-point changes or rebuilds, and the map cannot be saved. (Loops within the session still
  /// correct its drift where it leaves the map.) Without a loaded map this has no effect.
  bool localization_only = false;
  // Dense voxel map (M8, theory ch. 10). Probabilities are OctoMap's defaults [Hornung13].
  bool voxel_enable = true;
  double voxel_size_m = 0.05;
  double max_integration_range_m = 5.0;
  double voxel_hit_probability = 0.7;     ///< inverse sensor model, ray endpoint
  double voxel_miss_probability = 0.4;    ///< ... voxels the ray passed through
  double voxel_clamp_min = 0.12;          ///< clamping: no history is more certain than this ...
  double voxel_clamp_max = 0.97;          ///< ... so removed objects flip to free in ~10 rays
  double voxel_occupied_threshold = 0.8;  ///< confirmed occupied above (hysteresis)
  double voxel_free_threshold = 0.25;     ///< confirmed free below
  double change_dwell_s = 1.0;  ///< a new state must hold this long (and ≥ 3 scans) to count
  /// A change needs its neighbourhood (this radius) to agree: a surface moved by less is noise.
  double change_neighborhood_m = 0.15;
  int voxel_depth_step = 4;     ///< use every n-th disparity pixel
  double voxel_period_s = 0.5;  ///< integrate at most this often (keyframes are ~10 Hz)
  /// ... and, by motion (M10), only once the camera moved `voxel_min_distance_m` or turned
  /// `voxel_min_angle_deg` since the last integrated scan, or `voxel_max_interval_s` passed: a
  /// still camera re-integrates only that often (enough to keep watching for changes in front
  /// of it; change detection needs ≥ 3 scans over `change_dwell_s`, so a long interval delays
  /// change events). 0 / 0: every `voxel_period_s` (the previous behaviour).
  double voxel_min_distance_m = 0.0;
  double voxel_min_angle_deg = 0.0;
  double voxel_max_interval_s = 2.0;
  /// Floor height in the map frame for the 2-D grid's height band; NaN: estimate it.
  double grid_floor_z = std::numeric_limits<double>::quiet_NaN();
  // Rebuild after loop corrections moved integrated keyframes this much (at most every 5 s).
  double voxel_rebuild_translation_m = 0.1;
  double voxel_rebuild_rotation_deg = 2.0;
  /// A rebuild re-integrates every stored scan. Done at once it froze the loop-closure thread for
  /// up to 9 s (MH_04, ~200 scans). Instead a fresh map is built this many scans per keyframe
  /// while the current one keeps serving, and replaces it once caught up (theory ch. 10 §8.2).
  /// 0: all at once.
  int voxel_rebuild_scans_per_keyframe = 1;
  double grid_min_height_m = 0.05;  ///< height band projected into the 2D occupancy grid
  double grid_max_height_m = 1.8;
  double persistence_expected_lifetime_s = 7.0 * 24 * 3600;  ///< survival prior of map points
  double persistence_miss_probability = 0.2;                 ///< P(not detected | still there)
  double persistence_false_alarm_probability = 0.05;         ///< P(detected | gone)
  double persistence_prune_threshold = 0.1;  ///< posterior below which points are removed
  // Observations for the persistence filter (theory ch. 09 §4, M7).
  bool persistence_enable = true;
  double persistence_min_interval_s = 2.0;  ///< ≤ 1 update per point per interval (independence)
  double persistence_period_s = 0.5;        ///< run the observation step at most this often (cost)
  double persistence_max_unverified_s = 10.0;     ///< only update ≤ this long after a loop/reloc
  int persistence_neighbors = 8;                  ///< map keyframes checked per keyframe
  double persistence_max_distance_m = 3.0;        ///< ... within this distance
  double persistence_max_angle_deg = 40.0;        ///< ... and optical-axis angle
  double persistence_max_view_change_deg = 30.0;  ///< descriptor valid up to this viewing change
  double persistence_match_radius_px = 8.0;       ///< a matching descriptor this close = detected
  double persistence_disparity_sigma_px = 0.5;    ///< stereo disparity noise (depth tolerance)
  double persistence_miss_probability_no_depth = 0.4;  ///< P_M when depth is unavailable
  /// P(depth says "seen through" | point present): only a gross stereo error does that, so this
  /// observation is much stronger evidence of disappearance than a descriptor mismatch.
  double persistence_miss_probability_seen_through = 0.05;
  double stale_keyframe_fraction = 0.5;  ///< keyframes with more points pruned leave recognition
  // Map size (M7): on save, a keyframe's features are dropped if an already kept keyframe is
  // this close (same view) and its area did not change. 0 disables culling.
  double cull_distance_m = 0.3;
  double cull_angle_deg = 15.0;
  double changed_fraction = 0.3;  ///< keyframes that saw more misses than this keep features
  std::string map_path;           ///< map to load at start-up (empty → none)
  /// Localize in the loaded map without changing it (true), or let this session refine it.
  bool fix_loaded_map = true;
};

/// The complete configuration.
struct Config {
  CameraConfig camera;
  ImuConfig imu;
  FrontendConfig frontend;
  EstimatorConfig estimator;
  DynamicConfig dynamic;
  LoopClosureConfig loop_closure;
  MappingConfig mapping;

  /// Returns a list of human-readable problems; empty if the configuration is usable.
  std::vector<std::string> validate() const;
};

/// Load a configuration from a YAML file. Keys that are absent keep their defaults; unknown keys
/// produce a warning (they are usually typos). Throws ConfigError on I/O, parse or validation
/// errors.
Config loadConfig(const std::string& yaml_path);

/// Same as loadConfig, but from a YAML string (handy for tests).
Config loadConfigFromString(const std::string& yaml_text);

/// Serialize a configuration back to YAML (used to record the exact settings of every run).
std::string toYaml(const Config& config);

}  // namespace turkey
