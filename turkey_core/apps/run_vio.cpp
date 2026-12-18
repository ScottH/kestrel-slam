// SPDX-License-Identifier: Apache-2.0
//
// run_vio — runs the visual-inertial odometry on an ASL-format dataset (EuRoC, TUM-VI) and
// writes trajectories for evaluation; optionally visualizes everything in Foxglove.
//
//   run_vio <dataset_root> <config.yaml> <output_dir> [options]
//
// Options:
//   --start-frame S     skip the first S frames (e.g. an incomplete download)
//   --max-frames N      process at most N frames
//   --video FILE.mp4    write the front-end debug video
//   --foxglove          serve live visualization on ws://0.0.0.0:8765 (Foxglove → Open connection)
//   --port P            WebSocket port for --foxglove (default 8765)
//   --mcap FILE.mcap    record the visualization to an MCAP file (open it in Foxglove)
//   --rate R            pace processing at R× real time (e.g. 1.0 to watch live); default: as fast
//                       as possible
//   --async             run loop closure in its own thread as on the robot (default: inline, so
//                       results are reproducible)
//   --masks DIR         external masks (theory ch. 07 §5): DIR/<left image file name>, 8-bit,
//                       non-zero = exclude (e.g. people from a segmentation network). Frames
//                       without a mask file run unmasked.
//   --inject-dynamic    paint a large moving object crossing the view into both images
//                       (turkey/eval/dynamic_overlay.hpp), to test dynamic-object handling
//   --oracle-mask       with --inject-dynamic: also pass the painted pixels as the external mask
//                       (perfect segmentation: the upper bound for the ablation)
//   --load-map FILE     start in a saved keyframe map (M6): relocalize, then map frame = its frame
//   --save-map FILE     write the keyframe map at the end (e.g. map.yml.gz)
//
// Writes, in TUM format ("t x y z qx qy qz qw", world ← body):
//   <output_dir>/estimate.tum      every processed frame (IMU-predicted between keyframes)
//   <output_dir>/keyframes.tum     keyframes only (smoothed estimates)
//   <output_dir>/estimate_map.tum  every frame in the loop-corrected map frame (online)
//   <output_dir>/keyframes_map.tum final pose-graph keyframe poses (after all loop closures)
//   <output_dir>/groundtruth.tum   the dataset's ground truth, if it has one
//   <output_dir>/config.yaml       the exact configuration used
//   <output_dir>/grid.pgm/.yaml    the 2-D occupancy grid in ROS map_server format (Nav2 loads it)
//   <output_dir>/voxels.ot         the voxel map (OctoMap; open with octovis)
//   <output_dir>/voxels.ply        occupied voxel centres (map frame), for evaluation/meshing tools
//   <output_dir>/changes.txt       every confirmed change: t x y z appeared(1)/disappeared(0)
// Score with:  tools/evaluate.py <output_dir>

#include <malloc.h>
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <numeric>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "turkey/common/logging.hpp"
#include "turkey/config.hpp"
#include "turkey/eval/dynamic_overlay.hpp"
#include "turkey/io/euroc.hpp"
#include "turkey/io/trajectory_io.hpp"
#include "turkey/slam_system.hpp"
#ifdef TURKEY_WITH_FOXGLOVE
#include "turkey/viz/foxglove_visualizer.hpp"
#endif

namespace {

/// Resident memory of this process [MB] (Linux /proc; 0 elsewhere).
double residentMb() {
  std::ifstream statm("/proc/self/statm");
  long pages_total = 0, pages_resident = 0;
  if (!(statm >> pages_total >> pages_resident)) return 0.0;
  return static_cast<double>(pages_resident) * static_cast<double>(sysconf(_SC_PAGESIZE)) / 1e6;
}

/// Peak resident memory of this process [MB].
double peakResidentMb() {
  rusage usage{};
  getrusage(RUSAGE_SELF, &usage);
  return static_cast<double>(usage.ru_maxrss) / 1e3;  // kB on Linux
}

/// Least-squares slope of y over x (0 with fewer than two distinct x).
double slope(const std::vector<std::pair<double, double>>& xy) {
  if (xy.size() < 2) return 0.0;
  double mx = 0, my = 0;
  for (const auto& [x, y] : xy) {
    mx += x;
    my += y;
  }
  mx /= static_cast<double>(xy.size());
  my /= static_cast<double>(xy.size());
  double sxy = 0, sxx = 0;
  for (const auto& [x, y] : xy) {
    sxy += (x - mx) * (y - my);
    sxx += (x - mx) * (x - mx);
  }
  return sxx > 0 ? sxy / sxx : 0.0;
}

double percentile(std::vector<double> v, double p) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  return v[static_cast<std::size_t>(p * (v.size() - 1))];
}

/// Ground-truth pose nearest in time (ground truth is ≥ 100 Hz, so nearest is good enough for
/// display; evaluation uses evo's proper association).
const turkey::GroundTruthPose* nearestGroundTruth(const std::vector<turkey::GroundTruthPose>& gt,
                                                  double t) {
  if (gt.empty()) return nullptr;
  auto it = std::lower_bound(gt.begin(), gt.end(), t,
                             [](const turkey::GroundTruthPose& g, double v) { return g.t < v; });
  if (it == gt.end()) it = std::prev(it);
  if (it != gt.begin() && std::abs(std::prev(it)->t - t) < std::abs(it->t - t)) it = std::prev(it);
  return std::abs(it->t - t) < 0.05 ? &*it : nullptr;
}

int usage() {
  std::cerr << "usage: run_vio <dataset_root> <config.yaml> <output_dir> [--start-frame S] "
               "[--max-frames N] [--video FILE.mp4] [--foxglove] [--port P] [--mcap FILE.mcap] "
               "[--rate R]\n";
  return 2;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) return usage();
  std::size_t max_frames = 0, start_frame = 0;
  std::string video_path, mcap_path;
  bool foxglove_live = false, async_loops = false, inject_dynamic = false, oracle_mask = false;
  std::string mask_dir, load_map, save_map;
  int port = 8765;
  double rate = 0.0;
  for (int i = 4; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--start-frame" && i + 1 < argc) {
      start_frame = std::stoul(argv[++i]);
    } else if (a == "--max-frames" && i + 1 < argc) {
      max_frames = std::stoul(argv[++i]);
    } else if (a == "--video" && i + 1 < argc) {
      video_path = argv[++i];
    } else if (a == "--foxglove") {
      foxglove_live = true;
    } else if (a == "--port" && i + 1 < argc) {
      port = std::stoi(argv[++i]);
    } else if (a == "--mcap" && i + 1 < argc) {
      mcap_path = argv[++i];
    } else if (a == "--masks" && i + 1 < argc) {
      mask_dir = argv[++i];
    } else if (a == "--load-map" && i + 1 < argc) {
      load_map = argv[++i];
    } else if (a == "--save-map" && i + 1 < argc) {
      save_map = argv[++i];
    } else if (a == "--inject-dynamic") {
      inject_dynamic = true;
    } else if (a == "--oracle-mask") {
      oracle_mask = true;
    } else if (a == "--async") {
      async_loops = true;
    } else if (a == "--rate" && i + 1 < argc) {
      rate = std::stod(argv[++i]);
    } else {
      return usage();
    }
  }

  try {
    turkey::Config config = turkey::loadConfig(argv[2]);
    config.loop_closure.synchronous = !async_loops;
    const turkey::EurocDataset dataset(argv[1]);
    const std::filesystem::path out_dir(argv[3]);
    std::filesystem::create_directories(out_dir);
    std::ofstream est(out_dir / "estimate.tum"), kfs(out_dir / "keyframes.tum"),
        est_map(out_dir / "estimate_map.tum");
    const auto& ground_truth = dataset.groundTruth();
    if (!ground_truth.empty()) {
      std::ofstream gt(out_dir / "groundtruth.tum");
      for (const auto& g : ground_truth) turkey::writeTum(gt, g.t, g.T_world_body);
    }

    if (!load_map.empty()) config.mapping.map_path = load_map;
    std::ofstream(out_dir / "config.yaml") << turkey::toYaml(config);
    turkey::SlamSystem slam(config);
    turkey::VisualInertialOdometry& vio = slam.odometry();

    // --- optional Foxglove visualization -----------------------------------------------------
#ifdef TURKEY_WITH_FOXGLOVE
    std::unique_ptr<turkey::FoxgloveVisualizer> viz;
    // Sensor time of the frame being processed, used to stamp log messages. Starts at the first
    // frame so messages logged before it do not land at t = 0 (1970) on the Foxglove timeline.
    double viz_time = start_frame < dataset.images().size() ? dataset.images()[start_frame].t : 0.0;
    if (foxglove_live || !mcap_path.empty()) {
      turkey::FoxgloveOptions fo;
      fo.websocket = foxglove_live;
      fo.port = static_cast<uint16_t>(port);
      fo.mcap_path = mcap_path;
      viz = std::make_unique<turkey::FoxgloveVisualizer>(fo, vio.rig());
      // Mirror log messages into Foxglove's Log panel (and keep printing them).
      turkey::setLogSink(
          [&viz, &viz_time](turkey::LogLevel level, const char*, int, const std::string& msg) {
            std::cerr << "[turkey] [" << turkey::toString(level) << "] " << msg << '\n';
            if (viz) viz->logMessage(viz_time, level, msg);
          });
    }
#else
    if (foxglove_live || !mcap_path.empty()) {
      TLOG_ERROR("built without the Foxglove SDK: --foxglove/--mcap unavailable");
      return 1;
    }
#endif

    const auto& images = dataset.images();
    const auto& imu = dataset.imu();
    // Frames [start_frame, end): e.g. to skip a damaged or incomplete beginning of a sequence.
    const std::size_t end =
        max_frames > 0 ? std::min(images.size(), start_frame + max_frames) : images.size();
    const std::size_t n = end > start_frame ? end - start_frame : 0;
    TLOG_INFO("run_vio: " << n << " frames, " << imu.size() << " IMU samples → " << out_dir);

    std::unique_ptr<turkey::DynamicOverlay> overlay;
    if (inject_dynamic) {
      overlay = std::make_unique<turkey::DynamicOverlay>(vio.rig(), config.camera.width,
                                                         config.camera.height);
      TLOG_INFO("injecting a moving object (disparity " << overlay->disparityPx() << " px)");
    }

    cv::VideoWriter video;
    std::vector<double> frame_ms, solve_ms;
    // Memory over (data) time, sampled every 100 frames: growth per minute is an M10 metric
    // (weeks of operation need a bounded map, SLAM Handbook §18.8).
    std::vector<std::pair<double, double>> rss_samples;
    double first_estimate_t = -1.0;
    int keyframes = 0, resets = 0, outliers = 0, removed_factors = 0;
    int masked_frames = 0, overlay_frames = 0;
    double blocked_sum = 0.0;
    std::size_t next_imu = 0;
    // Ground truth lives in its own world frame; for display it is aligned to the estimate's
    // world frame with the first estimated pose (evaluation does a proper SE(3) fit instead).
    std::optional<gtsam::Pose3> T_est_gt;
    double last_map_viz = -1e18;
    std::vector<turkey::ChangeEvent> all_changes;  // every snapshot drains the closer's events
    const auto wall_start = std::chrono::steady_clock::now();
    const double t_first = start_frame < images.size() ? images[start_frame].t : 0.0;

    // One frame's result (sequential: this frame's; pipelined: the previous frame's).
    std::size_t handled = 0;
    const auto handle = [&](const std::optional<turkey::SlamSystem::Output>& slam_out) {
      if (!slam_out) return;
      const double t = slam_out->t;
      const cv::Mat& left = slam_out->left;
      const turkey::FeatureFrame& frame = slam_out->frame;
      const turkey::VioEstimator::Output* out = &slam_out->odometry;
      // Compute time of this frame (front end + estimator + loop closure), as one addStereo().
      const double ms = slam_out->track_ms + slam_out->estimate_ms + slam_out->loop_ms;
      frame_ms.push_back(ms);

#ifdef TURKEY_WITH_FOXGLOVE
      if (viz) {
        turkey::FrameExtras extras;
        extras.frame_ms = ms;
        if (slam.loopCloser()) extras.loops = static_cast<int>(slam.loopCloser()->loops().size());
        const auto* gt = nearestGroundTruth(ground_truth, t);
        if (gt && out->initialized) {
          if (!T_est_gt) {
            T_est_gt = out->state.pose() * gt->T_world_body.inverse();
            std::vector<gtsam::Pose3> path;
            for (std::size_t k = 0; k < ground_truth.size(); k += 10) {
              path.push_back(*T_est_gt * ground_truth[k].T_world_body);
            }
            viz->logGroundTruthPath(t, path);
          }
          extras.ground_truth = *T_est_gt * gt->T_world_body;
        }
        viz->logFrame(t, left, frame, *out, extras);
        if (out->is_keyframe) {
          // One snapshot of the window serves both the landmark cloud and the factor graph.
          const auto graph = vio.estimator().windowGraph();
          viz->logLandmarks(t, graph.landmarks);
          viz->logWindowGraph(t, graph);
        }
        if (out->is_keyframe && slam.loopCloser()) {
          const auto* lc = slam.loopCloser();
          std::vector<gtsam::Pose3> path;
          std::map<int, gtsam::Point3> position;
          for (const auto& [id, kt, pose] : lc->keyframePoses()) {
            path.push_back(pose);
            position[id] = pose.translation();
          }
          std::vector<std::pair<gtsam::Point3, gtsam::Point3>> edges;
          for (const auto& loop : lc->loops()) {
            if (position.count(loop.query_id) && position.count(loop.match_id)) {
              edges.emplace_back(position[loop.match_id], position[loop.query_id]);
            }
          }
          viz->logLoopClosure(t, slam_out->T_map_odom, path, edges);
        }
        // Dense map, changes and map points: every ~2 s is plenty to watch it grow.
        if (out->is_keyframe && slam.loopCloser() && t - last_map_viz >= 2.0) {
          last_map_viz = t;
          auto* lc = const_cast<turkey::LoopCloser*>(slam.loopCloser());
          const auto snap = lc->voxelSnapshot();
          all_changes.insert(all_changes.end(), snap.events.begin(), snap.events.end());
          viz->logVoxelMap(t, snap.occupied, snap.voxel_size, snap.grid);
          viz->logChanges(t, snap.events, snap.voxel_size);
          std::vector<std::pair<gtsam::Point3, float>> pts;
          for (const auto& mp : lc->mapPoints()) pts.emplace_back(mp.p, mp.persistence);
          viz->logMapPoints(t, pts);
          int alive = 0, pruned = 0;
          lc->pointCounts(&alive, &pruned);
          std::ostringstream js;
          js << "{\"occupied_voxels\":" << snap.occupied.size() << ",\"scans\":" << snap.scans
             << ",\"integration_ms\":" << snap.integration_ms << ",\"appeared\":" << snap.appeared
             << ",\"disappeared\":" << snap.disappeared << ",\"rebuilds\":" << snap.rebuilds
             << ",\"map_points\":" << pts.size() << ",\"points_alive\":" << alive
             << ",\"points_pruned\":" << pruned << "}";
          viz->logMapStats(t, js.str());
        }
      }
#endif
      if (!out->initialized) return;
      if (first_estimate_t < 0) first_estimate_t = t;

      turkey::writeTum(est, t, out->state.pose());
      // In a loaded map, the map frame exists only after relocalization.
      if (slam_out->localized) turkey::writeTum(est_map, t, slam_out->T_map_body);
      if (out->is_keyframe) {
        turkey::writeTum(kfs, t, out->state.pose());
        ++keyframes;
        solve_ms.push_back(out->solve_ms);
      }
      resets += out->reset;
      outliers += static_cast<int>(out->outlier_ids.size());
      removed_factors += out->removed_factors;
      if (const auto* heat = vio.heatGrid()) blocked_sum += heat->blockedFraction();
      if (!video_path.empty()) {
        const cv::Mat canvas = turkey::FeatureTracker::drawDebug(left, frame);
        if (!video.isOpened()) {
          video.open(video_path, cv::VideoWriter::fourcc('m', 'p', '4', 'v'), config.camera.rate_hz,
                     canvas.size());
        }
        video.write(canvas);
      }
      if (++handled % 200 == 0) {
        const auto& p = out->state.position();
        TLOG_INFO("frame " << handled << "/" << n << "  t=" << std::fixed << std::setprecision(2)
                           << t << "  p=(" << p.x() << ", " << p.y() << ", " << p.z()
                           << ")  landmarks " << out->landmarks_in_window);
      }
    };
    for (std::size_t i = start_frame; i < end; ++i) {
      const double t = images[i].t;
      if (rate > 0.0) {  // pace to `rate` × real time
        const auto due = wall_start + std::chrono::duration<double>((t - t_first) / rate);
        std::this_thread::sleep_until(due);
      }
      // Deliver IMU up to (and a little past) the frame, as a live driver would.
      while (next_imu < imu.size() && imu[next_imu].t <= t + 0.02) vio.addImu(imu[next_imu++]);
      auto [left, right] = dataset.loadStereo(i);
      cv::Mat mask;
      if (!mask_dir.empty()) {
        const auto file =
            std::filesystem::path(mask_dir) / std::filesystem::path(images[i].left_path).filename();
        if (std::filesystem::exists(file)) mask = cv::imread(file.string(), cv::IMREAD_GRAYSCALE);
        masked_frames += !mask.empty();
      }
      if (overlay) {
        const cv::Mat painted = overlay->apply(t - t_first, &left, &right);
        overlay_frames += !painted.empty();
        if (oracle_mask && !painted.empty()) {
          mask = mask.empty() ? painted : (mask | painted);
        }
      }
#ifdef TURKEY_WITH_FOXGLOVE
      viz_time = t;
#endif

      // Sequential: track, estimate, result. Pipelined (estimator.pipelined): track this frame
      // while the previous one's estimator finishes, then take that result and start this one.
      if (slam.track(t, left, right, mask)) {
        if (slam.started()) handle(slam.collect());
        slam.start();
        if (!slam.pipelined()) handle(slam.collect());
      }
      if ((i - start_frame) % 100 == 0) rss_samples.emplace_back(t, residentMb());
    }
    if (slam.started()) handle(slam.collect());  // the last frame (pipelined)
    (void)T_est_gt;
    // Let loop closure finish, then write the final optimized keyframe trajectory.
    slam.finish();
    // Throughput: with a pipelined estimator, frames overlap, so their compute times (frame_ms)
    // add up to more than this.
    const double wall_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count();
    if (!save_map.empty())
      slam.saveMap(save_map, std::filesystem::path(argv[1]).filename().string());
    int loops = 0;
    double relocalized_after = -1.0;
    // The dense map at the final poses: grid for Nav2, voxels for inspection.
    turkey::LoopCloser::VoxelSnapshot voxels;
    if (auto* lc = const_cast<turkey::LoopCloser*>(slam.loopCloser()); lc && lc->hasVoxels()) {
      voxels = lc->voxelSnapshot();
      all_changes.insert(all_changes.end(), voxels.events.begin(), voxels.events.end());
      turkey::saveMapServerGrid(voxels.grid, (out_dir / "grid").string());
      lc->saveVoxels((out_dir / "voxels.ot").string());
      std::ofstream ply(out_dir / "voxels.ply");
      ply << "ply\nformat ascii 1.0\nelement vertex " << voxels.occupied.size()
          << "\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
      for (const auto& v : voxels.occupied) ply << v.x() << ' ' << v.y() << ' ' << v.z() << '\n';
      std::ofstream ch(out_dir / "changes.txt");
      ch << "# t x y z appeared\n" << std::fixed;
      for (const auto& e : all_changes) {
        ch << std::setprecision(6) << e.t << ' ' << std::setprecision(3) << e.center.x() << ' '
           << e.center.y() << ' ' << e.center.z() << ' ' << (e.appeared ? 1 : 0) << '\n';
      }
#ifdef TURKEY_WITH_FOXGLOVE
      if (viz && end > start_frame) {
        viz->logVoxelMap(images[end - 1].t, voxels.occupied, voxels.voxel_size, voxels.grid);
      }
#endif
    }
    turkey::PersistenceStats ps;
    int points_alive = 0, points_pruned = 0;
    if (const auto* lc = slam.loopCloser()) {
      ps = lc->persistenceStats();
      lc->pointCounts(&points_alive, &points_pruned);
    }
    if (const auto* lc = slam.loopCloser(); lc && lc->hasMap() && lc->relocalizationTime() >= 0) {
      relocalized_after = lc->relocalizationTime() - t_first;
    }
    if (const auto* lc = slam.loopCloser()) {
      std::ofstream kfm(out_dir / "keyframes_map.tum");
      for (const auto& [id, kt, pose] : lc->keyframePoses()) turkey::writeTum(kfm, kt, pose);
      loops = static_cast<int>(lc->loops().size());
      turkey::writeLoops((out_dir / "loops.txt").string(), lc->loops());
    }
    std::printf("loop closures %d\n", loops);
    std::printf("frames %zu, keyframes %d, resets %d, outliers reported %d\n", n, keyframes, resets,
                outliers);
    std::printf("time / frame [ms]     median %.1f  p95 %.1f\n", percentile(frame_ms, 0.5),
                percentile(frame_ms, 0.95));
    std::printf("solve / keyframe [ms] median %.1f  p95 %.1f\n", percentile(solve_ms, 0.5),
                percentile(solve_ms, 0.95));
    // Machine-readable run statistics (tools/regression_report.py reads these).
    // Growth over the second half of the run (the first half includes start-up allocations).
    std::vector<std::pair<double, double>> late(
        rss_samples.begin() + static_cast<std::ptrdiff_t>(rss_samples.size() / 2),
        rss_samples.end());
    const double rss_growth_mb_per_min = slope(late) * 60.0;
    double loop_closer_s = 0.0;  // the loop closer's work, all keyframes (inline or threaded)
    if (const auto* lc = slam.loopCloser()) {
      for (const auto& kt : lc->keyframeTimings()) loop_closer_s += kt.total / 1000.0;
    }
    std::ofstream(out_dir / "run_stats.json")
        << "{\n  \"frames\": " << n << ",\n  \"keyframes\": " << keyframes
        << ",\n  \"map_keyframes\": " << keyframes - slam.skippedKeyframes()
        << ",\n  \"resets\": " << resets << ",\n  \"outliers\": " << outliers
        << ",\n  \"loops\": " << loops
        << ",\n  \"loop_closure_async\": " << (async_loops ? "true" : "false")
        << ",\n  \"pipelined\": " << (slam.pipelined() ? "true" : "false")
        << ",\n  \"wall_s\": " << wall_s
        << ",\n  \"loop_closer_s\": " << loop_closer_s
        << ",\n  \"localization_only\": " << (config.mapping.localization_only ? "true" : "false")
        << ",\n  \"frame_ms_median\": " << percentile(frame_ms, 0.5)
        << ",\n  \"frame_ms_p95\": " << percentile(frame_ms, 0.95)
        << ",\n  \"frame_ms_p99\": " << percentile(frame_ms, 0.99)
        << ",\n  \"frame_ms_max\": " << percentile(frame_ms, 1.0)
        << ",\n  \"solve_ms_median\": " << percentile(solve_ms, 0.5)
        << ",\n  \"solve_ms_p95\": " << percentile(solve_ms, 0.95)
        << ",\n  \"solve_ms_p99\": " << percentile(solve_ms, 0.99)
        << ",\n  \"rss_peak_mb\": " << peakResidentMb() << ",\n  \"rss_end_mb\": " << residentMb()
        << ",\n  \"heap_in_use_mb\": " << static_cast<double>(mallinfo2().uordblks) / 1e6
        << ",\n  \"heap_free_mb\": " << static_cast<double>(mallinfo2().fordblks) / 1e6
        << ",\n  \"rss_growth_mb_per_min\": " << rss_growth_mb_per_min
        << ",\n  \"first_estimate_after_s\": "
        << (first_estimate_t < 0 ? -1.0 : first_estimate_t - t_first)
        << ",\n  \"dynamic_enabled\": " << (config.dynamic.enable ? "true" : "false")
        << ",\n  \"removed_factors\": " << removed_factors
        << ",\n  \"heat_blocked_fraction_mean\": " << (n ? blocked_sum / n : 0.0)
        << ",\n  \"masked_frames\": " << masked_frames
        << ",\n  \"injected_frames\": " << overlay_frames
        << ",\n  \"map_loaded\": " << (load_map.empty() ? "false" : "true")
        << ",\n  \"relocalized_after_s\": " << relocalized_after
        << ",\n  \"voxels\": {\"occupied\": " << voxels.occupied.size()
        << ", \"scans\": " << voxels.scans << ", \"appeared\": " << voxels.appeared
        << ", \"disappeared\": " << voxels.disappeared << ", \"rebuilds\": " << voxels.rebuilds
        << ", \"grid_cells\": " << voxels.grid.cells.size()
        << ", \"floor_z\": " << voxels.grid.floor_z
        << ", \"last_integration_ms\": " << voxels.integration_ms
        << ", \"tracked_voxels\": " << voxels.tracked_voxels
        << ", \"stored_points\": " << voxels.stored_points
        << ", \"tree_mb\": " << voxels.tree_bytes / 1e6
        << ", \"last_rebuild_s\": " << voxels.last_rebuild_s
        << ", \"integration_ms_median\": " << percentile(voxels.integration_history_ms, 0.5)
        << ", \"integration_ms_p95\": " << percentile(voxels.integration_history_ms, 0.95)
        << ", \"mean_per_scan\": {\"rays_ms\": "
        << voxels.timing_total.rays_ms /
               std::max<std::size_t>(1, voxels.integration_history_ms.size())
        << ", \"update_ms\": "
        << voxels.timing_total.update_ms /
               std::max<std::size_t>(1, voxels.integration_history_ms.size())
        << ", \"changes_ms\": "
        << voxels.timing_total.changes_ms /
               std::max<std::size_t>(1, voxels.integration_history_ms.size())
        << ", \"maintenance_ms\": "
        << voxels.timing_total.maintenance_ms /
               std::max<std::size_t>(1, voxels.integration_history_ms.size())
        << ", \"points\": "
        << voxels.timing_total.points /
               std::max<std::size_t>(1, voxels.integration_history_ms.size())
        << ", \"endpoints\": "
        << voxels.timing_total.endpoints /
               std::max<std::size_t>(1, voxels.integration_history_ms.size())
        << ", \"free_cells\": "
        << voxels.timing_total.free_cells /
               std::max<std::size_t>(1, voxels.integration_history_ms.size())
        << "}}" << ",\n  \"persistence\": {\"keyframe_pairs\": " << ps.keyframes_checked
        << ", \"detected\": " << ps.detected << ", \"missed\": " << ps.missed
        << ", \"seen_through\": " << ps.seen_through << ", \"occluded\": " << ps.occluded
        << ", \"no_depth\": " << ps.no_depth << ", \"pruned\": " << ps.pruned
        << ", \"points_alive\": " << points_alive << ", \"points_pruned\": " << points_pruned
        << "}\n}\n";
#ifdef TURKEY_WITH_FOXGLOVE
    turkey::setLogSink({});  // the visualizer is about to be destroyed
#endif
  } catch (const std::exception& e) {
    turkey::setLogSink({});
    TLOG_ERROR(e.what());
    return 1;
  }
  return 0;
}
