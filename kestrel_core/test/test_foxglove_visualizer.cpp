// SPDX-License-Identifier: Apache-2.0
//
// Smoke test for kestrel/viz/foxglove_visualizer.hpp: drives the visualizer with synthetic
// frames and checks that a non-trivial MCAP file is produced and that the WebSocket server can
// be started (built only when the Foxglove SDK is available).

#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <limits>
#include <opencv2/core.hpp>

#include "kestrel/config.hpp"
#include "kestrel/viz/foxglove_visualizer.hpp"
#include "kestrel/viz/map_view.hpp"

namespace kestrel {
namespace {

namespace fs = std::filesystem;

TEST(FoxgloveVisualizer, WritesMcapAndServesWebSocket) {
  const Config config;
  const StereoRig rig(config.camera);
  const fs::path path =
      fs::temp_directory_path() / ("kestrel_viz_" + std::to_string(::getpid()) + ".mcap");
  {
    FoxgloveOptions options;
    options.mcap_path = path.string();
    options.websocket = true;
    options.host = "127.0.0.1";
    options.port = 0;  // any free port
    FoxgloveVisualizer viz(options, rig);

    cv::Mat image(config.camera.height, config.camera.width, CV_8UC1);
    cv::randu(image, 0, 255);
    for (int i = 0; i < 20; ++i) {
      const double t = 100.0 + i * 0.05;
      FeatureFrame frame;
      frame.t = t;
      for (int k = 0; k < 30; ++k) {
        TrackedFeature f;
        f.id = k;
        f.track_length = i + 1;
        f.left_raw = f.left_rect = cv::Point2f(20.0f + 10 * k, 50.0f + i);
        f.prev_left_raw = f.left_raw - cv::Point2f(0, 1);
        f.has_right = k % 2 == 0;
        frame.features.push_back(f);
      }
      VioEstimator::Output out;
      out.t = t;
      out.initialized = true;
      out.is_keyframe = i % 3 == 0;
      out.state = gtsam::NavState(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.1 * i, 0, 0)),
                                  gtsam::Vector3(2, 0, 0));
      FrameExtras extras;
      extras.ground_truth = out.state.pose();
      viz.logFrame(t, image, frame, out, extras);
      if (out.is_keyframe) viz.logLandmarks(t, {{1, gtsam::Point3(1, 2, 3)}, {2, gtsam::Point3()}});
    }
    VioEstimator::WindowGraph graph;
    graph.keyframes = {{0, gtsam::Pose3()},
                       {1, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1, 0, 0))}};
    graph.landmarks = {{5, gtsam::Point3(2, 1, 3)}, {6, gtsam::Point3(2, -1, 3)}};
    graph.newest_observations = {5, 6, 7};  // 7 is not in the window: must be skipped
    graph.imu_factors = 1;
    graph.visual_factors = 4;
    viz.logWindowGraph(100.5, graph);
    viz.logLoopClosure(100.5, gtsam::Pose3(), {gtsam::Pose3(), gtsam::Pose3()},
                       {{gtsam::Point3(0, 0, 0), gtsam::Point3(1, 1, 0)}});
    viz.logGroundTruthPath(100.0, {gtsam::Pose3(), gtsam::Pose3()});
    // Dense map (M8) and map points (M7).
    OccupancyGrid2D grid;
    grid.width = 4;
    grid.height = 3;
    grid.cells = {-1, 0, 100, 0, 0, 0, 100, -1, -1, -1, 0, 0};
    viz.logVoxelMap(100.6, {gtsam::Point3(1, 0, 0.5), gtsam::Point3(1, 0.05, 0.5)}, 0.05, grid);
    viz.logChanges(
        100.6, {{100.6, gtsam::Point3(1, 0, 0.5), true}, {100.6, gtsam::Point3(2, 0, 0.5), false}},
        0.05);
    viz.logMapPoints(100.6, {{gtsam::Point3(1, 2, 3), 0.9f}, {gtsam::Point3(1, 2, 4), 0.05f}});
    viz.logMapStats(100.6, "{\"occupied_voxels\":2}");
    viz.logMessage(100.0, LogLevel::kInfo, "hello from the test");
  }  // destructor finishes the MCAP file
  ASSERT_TRUE(fs::exists(path));
  EXPECT_GT(fs::file_size(path), 20000u) << "MCAP suspiciously small";
  fs::remove(path);
}

TEST(MapView, ShowsSessionsLoopsPointsAndVoxels) {
  Config config;
  const StereoRig rig(config.camera);
  // Two sessions of three keyframes, odometry edges along each and one loop edge joining them.
  KeyframeMap map;
  map.sessions = {{0, "first walk", 100.0, 3}, {1, "second walk", 500.0, 3}};
  for (int s = 0; s < 2; ++s) {
    for (int i = 0; i < 3; ++i) {
      MapKeyframe k;
      k.id = s * 1000000 + i;
      k.session = s;
      k.t = (s == 0 ? 100.0 : 500.0) + i;
      k.T_map_body = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(i, s * 0.5, 0));
      k.keypoints = {{10, 10}, {20, 20}, {30, 30}};
      k.points = {{0, 0, 2}, {0.5f, 0, 3}, {0, 0, std::numeric_limits<float>::quiet_NaN()}};
      map.keyframes.push_back(k);
      if (i > 0) map.edges.push_back({k.id - 1, k.id, gtsam::Pose3(), gtsam::Vector6::Ones()});
    }
  }
  map.keyframes[1].stale = true;  // stale keyframes keep their pose but show no points
  MapEdge loop{2, 1000000, gtsam::Pose3(), gtsam::Vector6::Ones()};
  loop.loop = true;
  map.edges.push_back(loop);

  const fs::path dir =
      fs::temp_directory_path() / ("kestrel_mapview_" + std::to_string(::getpid()));
  fs::create_directories(dir);
  const fs::path voxel_file = dir / "map.yml.gz.voxels.ot";
  {
    VoxelMap voxels(config.mapping);
    voxels.save(voxel_file.string());
  }
  const SavedMapView view(map, rig, config.mapping, voxel_file.string());
  const auto& s = view.summary();
  EXPECT_EQ(s.sessions, 2);
  EXPECT_EQ(s.keyframes, 6);
  EXPECT_EQ(s.odometry_edges, 4);
  EXPECT_EQ(s.loop_edges, 1);
  EXPECT_EQ(s.points, 5 * 2);  // 5 keyframes that are not stale, 2 points with depth each
  EXPECT_EQ(s.voxels, 0);      // an empty voxel map, but one was loaded
  EXPECT_DOUBLE_EQ(s.t, 502.0);
  EXPECT_EQ(SavedMapView(map, rig, config.mapping, (dir / "missing.ot").string()).summary().voxels,
            -1);

  const fs::path mcap = dir / "map.mcap";
  {
    FoxgloveOptions options;
    options.mcap_path = mcap.string();
    FoxgloveVisualizer viz(options, rig);
    view.log(viz);
    view.log(viz);  // again, as for a late WebSocket client
  }
  ASSERT_TRUE(fs::exists(mcap));
  EXPECT_GT(fs::file_size(mcap), 1000u);
  fs::remove_all(dir);
}

TEST(FoxgloveVisualizer, ReportsUnusableMcapPath) {
  const Config config;
  const StereoRig rig(config.camera);
  FoxgloveOptions options;
  options.mcap_path = "/nonexistent-dir/x.mcap";
  EXPECT_THROW(FoxgloveVisualizer(options, rig), std::runtime_error);
}

}  // namespace
}  // namespace kestrel
