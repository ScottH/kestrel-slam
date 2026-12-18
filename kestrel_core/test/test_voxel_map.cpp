// SPDX-License-Identifier: Apache-2.0
//
// Tests for the dense voxel map (M8, theory ch. 10) in a synthetic scene with exact geometry: a
// floor (z = 0), a wall at x = 4 m and an optional box, seen by a pinhole camera from a few
// poses. Covers change events (appeared, then disappeared, only where the box is), the dwell
// time (a passer-by is not a change), clamping (a voxel flips back within ~11 scans), change
// detection across a save/load, rebuilding after a pose correction, the 2-D grid, depth from
// disparity, and integration time.

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <random>
#include <set>
#include <tuple>

#include "kestrel/config.hpp"
#include "kestrel/mapping/voxel_map.hpp"

namespace kestrel {
namespace {

namespace fs = std::filesystem;

struct Box {
  gtsam::Point3 lo, hi;
  bool contains(const gtsam::Point3& p, double margin) const {
    return p.x() > lo.x() - margin && p.y() > lo.y() - margin && p.z() > lo.z() - margin &&
           p.x() < hi.x() + margin && p.y() < hi.y() + margin && p.z() < hi.z() + margin;
  }
};

const Box kBox{gtsam::Point3(1.6, -0.3, 0.0), gtsam::Point3(2.1, 0.3, 0.6)};

/// Camera looking along +x (camera z), at height 0.8 m, shifted sideways by `y`.
gtsam::Pose3 cameraAt(double y) {
  const gtsam::Rot3 R(gtsam::Point3(0, -1, 0), gtsam::Point3(0, 0, -1), gtsam::Point3(1, 0, 0));
  return gtsam::Pose3(R, gtsam::Point3(0.0, y, 0.8));
}

/// Ray-cast depth "scan": the first surface along each pixel ray (floor, wall, box), in the camera
/// frame; `w` × `h` pixels with a 74° horizontal field of view.
std::vector<cv::Point3f> scan(const gtsam::Pose3& T_map_cam, bool with_box, int w = 120,
                              int h = 90) {
  std::vector<cv::Point3f> out;
  const double f = w / 1.5, cx = w / 2.0, cy = h / 2.0;
  const gtsam::Point3 o = T_map_cam.translation();
  for (int v = 0; v < h; ++v) {
    for (int u = 0; u < w; ++u) {
      const gtsam::Point3 d =
          T_map_cam.rotation().rotate(gtsam::Point3((u - cx) / f, (v - cy) / f, 1).normalized());
      double best = 6.0;                                               // max range
      if (d.z() < -1e-6) best = std::min(best, -o.z() / d.z());        // floor
      if (d.x() > 1e-6) best = std::min(best, (4.0 - o.x()) / d.x());  // wall
      if (with_box) {                                                  // slab test
        double t0 = 0, t1 = 1e9;
        for (int a = 0; a < 3; ++a) {
          if (std::abs(d(a)) < 1e-9) {
            if (o(a) < kBox.lo(a) || o(a) > kBox.hi(a)) t0 = 1e9;
            continue;
          }
          double ta = (kBox.lo(a) - o(a)) / d(a), tb = (kBox.hi(a) - o(a)) / d(a);
          if (ta > tb) std::swap(ta, tb);
          t0 = std::max(t0, ta);
          t1 = std::min(t1, tb);
        }
        if (t0 <= t1 && t0 > 0) best = std::min(best, t0);
      }
      if (best >= 6.0) continue;
      const gtsam::Point3 p = T_map_cam.transformTo(gtsam::Point3(o + best * d));
      out.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()),
                       static_cast<float>(p.z()));
    }
  }
  return out;
}

class VoxelMapTest : public ::testing::Test {
 protected:
  /// Scans from five sideways positions, cycling; t advances 0.2 s per scan.
  std::vector<ChangeEvent> run(VoxelMap* map, int scans, bool with_box) {
    std::vector<ChangeEvent> events;
    for (int i = 0; i < scans; ++i, t_ += 0.2) {
      const gtsam::Pose3 pose = cameraAt(-0.4 + 0.2 * (i % 5));
      const auto e = map->integrate(t_, pose, scan(pose, with_box), id_++);
      events.insert(events.end(), e.begin(), e.end());
    }
    return events;
  }
  MappingConfig config_;
  double t_ = 0.0;
  int id_ = 0;
};

TEST_F(VoxelMapTest, BoxAppearsThenDisappearsOnlyWhereItIs) {
  VoxelMap map(config_);
  EXPECT_TRUE(run(&map, 10, false).empty()) << "exploring an empty room is not change";
  const auto appeared = run(&map, 15, true);
  const auto disappeared = run(&map, 30, false);

  int app_in = 0, app_out = 0, dis_in = 0, dis_out = 0;
  for (const auto& e : appeared) (e.appeared && kBox.contains(e.center, 0.1) ? app_in : app_out)++;
  for (const auto& e : disappeared)
    (!e.appeared && kBox.contains(e.center, 0.1) ? dis_in : dis_out)++;
  std::printf(
      "[changes] box added: %d appeared events in the box, %d elsewhere | box removed: %d "
      "disappeared in the box, %d elsewhere\n",
      app_in, app_out, dis_in, dis_out);
  EXPECT_GT(app_in, 20);
  EXPECT_EQ(app_out, 0);
  EXPECT_GT(dis_in, 20);
  EXPECT_EQ(dis_out, 0);
}

TEST_F(VoxelMapTest, APasserByIsNotAChange) {
  VoxelMap map(config_);
  run(&map, 10, false);
  // The box is there for two scans (0.4 s) — shorter than the 1 s dwell time.
  auto events = run(&map, 2, true);
  const auto after = run(&map, 20, false);
  events.insert(events.end(), after.begin(), after.end());
  std::printf("[dwell] passer-by: %zu change events\n", events.size());
  EXPECT_TRUE(events.empty());
}

TEST_F(VoxelMapTest, ClampingLetsAVoxelFlipBackQuickly) {
  // One ray, one voxel at its end: occupied 50 times (saturated at the clamp), then the ray goes
  // through it. Theory ch. 10 §3: (3.476 + 1.099) / 0.405 ≈ 11.3 misses to fall below p = 0.25.
  VoxelMap map(config_);
  const gtsam::Pose3 pose = cameraAt(0.0);
  const std::vector<cv::Point3f> hit = {{0, 0, 2.0f}}, through = {{0, 0, 3.0f}};
  for (int i = 0; i < 50; ++i) map.integrate(i * 0.1, pose, hit);
  int scans = 0;
  auto occupiedAt2m = [&]() {
    for (const auto& v : map.occupiedVoxels()) {
      if (std::abs(v.x() - 2.0) < 0.05 && std::abs(v.y()) < 0.05 && std::abs(v.z() - 0.8) < 0.05)
        return true;
    }
    return false;
  };
  ASSERT_TRUE(occupiedAt2m());
  const auto grid_before = map.projectGrid();
  for (; scans < 40 && occupiedAt2m(); ++scans) map.integrate(5 + scans * 0.1, pose, through);
  std::printf("[clamping] saturated voxel no longer occupied after %d free observations\n", scans);
  EXPECT_LE(scans, 12);
  (void)grid_before;
}

TEST_F(VoxelMapTest, ChangesAreDetectedAcrossSessions) {
  const std::string path =
      (fs::temp_directory_path() / ("kestrel_voxels_" + std::to_string(::getpid()) + ".ot"))
          .string();
  {
    VoxelMap session1(config_);
    run(&session1, 15, true);  // the box is there on day 1
    session1.save(path);
  }
  VoxelMap session2(config_);
  session2.load(path);
  const auto events = run(&session2, 30, false);  // ... and gone on day 2
  int dis_in = 0, other = 0;
  for (const auto& e : events) {
    if (!e.appeared && kBox.contains(e.center, 0.1)) {
      ++dis_in;
      continue;
    }
    ++other;
    std::printf("[sessions] other event: %s at (%.3f, %.3f, %.3f)\n",
                e.appeared ? "appeared" : "disappeared", e.center.x(), e.center.y(), e.center.z());
  }
  std::printf("[sessions] day 2 after loading day 1: %d disappeared in the box, %d other events\n",
              dis_in, other);
  EXPECT_GT(dis_in, 20);
  EXPECT_EQ(other, 0);
  fs::remove(path);
}

TEST_F(VoxelMapTest, GridShowsTheBoxThenFreeSpace) {
  VoxelMap map(config_);
  run(&map, 15, true);
  const OccupancyGrid2D with = map.projectGrid();
  auto cell = [](const OccupancyGrid2D& g, double x, double y) {
    const int cx = static_cast<int>((x - g.origin_x) / g.resolution);
    const int cy = static_cast<int>((y - g.origin_y) / g.resolution);
    return g.at(cx, cy);
  };
  // Occupied cells in the box's footprint. Only its visible faces become occupied: the top is
  // seen at a grazing angle (neighbouring rays pass through it) and the inside is never seen.
  auto footprint = [&](const OccupancyGrid2D& g) {
    int occupied = 0;
    for (double x = kBox.lo.x(); x < kBox.hi.x(); x += g.resolution) {
      for (double y = kBox.lo.y(); y < kBox.hi.y(); y += g.resolution)
        occupied += cell(g, x, y) == 100;
    }
    return occupied;
  };
  std::printf(
      "[grid] %d × %d cells, floor at %.3f m; box footprint: %d occupied cells; in front "
      "of it: %d\n",
      with.width, with.height, with.floor_z, footprint(with), cell(with, 1.0, 0.0));
  EXPECT_NEAR(with.floor_z, 0.0, 0.05);
  EXPECT_GE(footprint(with), 10) << "the box's front face (0.6 m wide = 12 cells)";
  EXPECT_EQ(cell(with, 1.0, 0.0), 0) << "free space in front of it";
  run(&map, 30, false);
  const OccupancyGrid2D without = map.projectGrid();
  EXPECT_EQ(footprint(without), 0) << "the box's footprint is free again";
  // Grid and voxels agree: every occupied grid cell has an occupied voxel in the band above it.
  int mismatches = 0;
  const auto voxels = map.occupiedVoxels();
  for (int y = 0; y < without.height; y += 3) {
    for (int x = 0; x < without.width; x += 3) {
      if (without.at(x, y) != 100) continue;
      const double cx = without.origin_x + (x + 0.5) * without.resolution;
      const double cy = without.origin_y + (y + 0.5) * without.resolution;
      bool found = false;
      for (const auto& v : voxels) {
        found |= std::abs(v.x() - cx) < without.resolution &&
                 std::abs(v.y() - cy) < without.resolution &&
                 v.z() > without.floor_z + config_.grid_min_height_m - without.resolution &&
                 v.z() < without.floor_z + config_.grid_max_height_m + without.resolution;
      }
      mismatches += !found;
    }
  }
  EXPECT_EQ(mismatches, 0);
}

// The grid is kept up to date column by column between projections (the map thread asks for it
// every couple of seconds); it must equal a full projection of the same map at any time.
TEST_F(VoxelMapTest, IncrementalGridEqualsFullProjection) {
  const std::string path =
      (fs::temp_directory_path() / ("kestrel_grid_" + std::to_string(::getpid()) + ".ot")).string();
  VoxelMap map(config_);
  auto check = [&](const char* when) {
    const OccupancyGrid2D inc = map.projectGrid();
    map.save(path);
    VoxelMap fresh(config_);
    fresh.load(path);  // indexed from scratch: its first projection walks the whole band
    const OccupancyGrid2D full = fresh.projectGrid();
    ASSERT_EQ(inc.width, full.width) << when;
    ASSERT_EQ(inc.height, full.height) << when;
    EXPECT_DOUBLE_EQ(inc.origin_x, full.origin_x) << when;
    EXPECT_DOUBLE_EQ(inc.origin_y, full.origin_y) << when;
    EXPECT_DOUBLE_EQ(inc.floor_z, full.floor_z) << when;
    int differ = 0;
    for (std::size_t i = 0; i < inc.cells.size(); ++i) differ += inc.cells[i] != full.cells[i];
    EXPECT_EQ(differ, 0) << when << ": cells differ";
  };
  for (int i = 0; i < 15; ++i) {
    run(&map, 1, true);
    map.projectGrid();  // as the map thread does between scans
  }
  check("box there");
  for (int i = 0; i < 20; ++i) {
    run(&map, 1, false);
    map.projectGrid();
  }
  check("box gone");
  // A loop correction: rebuild at shifted poses, sliced, while scans keep arriving and the map
  // thread keeps projecting.
  std::vector<std::pair<int, gtsam::Pose3>> corrected;
  for (int i = 0; i < id_; ++i) {
    corrected.emplace_back(i, cameraAt(-0.4 + 0.2 * (i % 5)) *
                                  gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.1, 0.0, 0.05)));
  }
  map.beginRebuild(corrected);
  bool done = false;
  for (int i = 0; !done && i < 200; ++i) {
    done = map.rebuildStep(3);
    if (i % 2 == 0) run(&map, 1, false);
    map.projectGrid();
  }
  ASSERT_TRUE(done);
  check("after a sliced rebuild");
  for (int i = 0; i < 10; ++i) {
    run(&map, 1, false);
    map.projectGrid();
  }
  check("scans after the rebuild");
  fs::remove(path);
}

TEST_F(VoxelMapTest, RebuildRemovesTheDoubleWall) {
  VoxelMap map(config_);
  std::vector<std::pair<int, gtsam::Pose3>> truth;
  for (int i = 0; i < 10; ++i) {
    const gtsam::Pose3 pose = cameraAt(-0.4 + 0.2 * (i % 5));
    // Half the scans were integrated with a pose 0.3 m off (before a loop closure fixed it).
    const gtsam::Pose3 used =
        i % 2 ? pose * gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, 0.3)) : pose;
    map.integrate(i * 0.2, used, scan(pose, false), i);
    truth.emplace_back(i, pose);
  }
  auto wallLayers = [&]() {  // distinct x layers of occupied voxels near the wall
    std::set<long> xs;
    for (const auto& v : map.occupiedVoxels()) {
      if (v.x() > 3.5 && v.z() > 0.3) xs.insert(std::lround(v.x() / map.resolution()));
    }
    return xs.size();
  };
  const std::size_t before = wallLayers();
  double dt = 0, dr = 0;
  map.poseChange(truth, &dt, &dr);
  map.rebuild(truth);
  const std::size_t after = wallLayers();
  std::printf("[rebuild] pose change %.2f m; wall voxel layers %zu → %zu\n", dt, before, after);
  EXPECT_NEAR(dt, 0.3, 1e-6);
  EXPECT_GT(before, after);
  EXPECT_LE(after, 2u);
}

TEST_F(VoxelMapTest, SlicedRebuildEqualsBlockingRebuildAndKeepsServing) {
  // Two maps, the same wrong poses for half the scans; one rebuilds at once, the other one scan
  // at a time while new scans keep arriving. Both must end with exactly the same map.
  VoxelMap blocking(config_), sliced(config_);
  std::vector<std::pair<int, gtsam::Pose3>> truth;
  for (int i = 0; i < 10; ++i) {
    const gtsam::Pose3 pose = cameraAt(-0.4 + 0.2 * (i % 5));
    const gtsam::Pose3 used =
        i % 2 ? pose * gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, 0.3)) : pose;
    blocking.integrate(i * 0.2, used, scan(pose, false), i);
    sliced.integrate(i * 0.2, used, scan(pose, false), i);
    truth.emplace_back(i, pose);
  }
  sliced.beginRebuild(truth);
  int steps = 0;
  bool done = false;
  // Meanwhile two more scans arrive (correct poses), into both maps.
  for (int i = 10; i < 12; ++i) {
    const gtsam::Pose3 pose = cameraAt(-0.3 + 0.1 * (i - 10));
    done = sliced.rebuildStep(1);
    ++steps;
    EXPECT_FALSE(done);
    EXPECT_TRUE(sliced.rebuilding());
    EXPECT_FALSE(sliced.occupiedVoxels().empty()) << "the old map keeps serving";
    sliced.integrate(2.0 + i * 0.2, pose, scan(pose, false), i);
    blocking.integrate(2.0 + i * 0.2, pose, scan(pose, false), i);
    truth.emplace_back(i, pose);
  }
  while (!done && steps < 100) {
    done = sliced.rebuildStep(1);
    ++steps;
  }
  blocking.rebuild(truth);
  std::printf("[sliced rebuild] caught up after %d steps (12 scans)\n", steps);
  ASSERT_TRUE(done);
  EXPECT_FALSE(sliced.rebuilding());
  EXPECT_EQ(steps, 12);
  auto key = [&](const gtsam::Point3& v) {
    return std::make_tuple(std::lround(v.x() / 0.05), std::lround(v.y() / 0.05),
                           std::lround(v.z() / 0.05));
  };
  std::set<std::tuple<long, long, long>> a, b;
  for (const auto& v : blocking.occupiedVoxels()) a.insert(key(v));
  for (const auto& v : sliced.occupiedVoxels()) b.insert(key(v));
  EXPECT_EQ(a, b);
}

TEST(VoxelMap, DepthFromDisparityIsCorrectAndDropsFlyingPixels) {
  Config config;
  const StereoRig rig(config.camera);
  const double fb = rig.focalLength() * rig.baseline();
  // Left half: a surface at 2 m; right half: 5 m. The step between them must not produce points
  // at intermediate depths.
  cv::Mat d(config.camera.height, config.camera.width, CV_32F);
  d.colRange(0, d.cols / 2).setTo(static_cast<float>(fb / 2.0));
  d.colRange(d.cols / 2, d.cols).setTo(static_cast<float>(fb / 5.0));
  const auto pts = VoxelMap::cloudFromDisparity(d, rig, 4);
  int near = 0, far = 0, between = 0;
  for (const auto& p : pts)
    (std::abs(p.z - 2.0) < 1e-3 ? near : (std::abs(p.z - 5.0) < 1e-3 ? far : between))++;
  std::printf("[depth] %zu points: %d at 2 m, %d at 5 m, %d in between\n", pts.size(), near, far,
              between);
  EXPECT_GT(near, 1000);
  EXPECT_GT(far, 1000);
  EXPECT_EQ(between, 0);
}

TEST(VoxelMap, IntegrationTime) {
  // A realistic scan: 212 × 120 = 25 k depth points (an 848 × 480 image, every 4th pixel) of the
  // floor / wall / box scene — spatially coherent like real depth, which the discrete update uses.
  MappingConfig config;
  VoxelMap map(config);
  double total = 0;
  const int n = 10;
  std::size_t points = 0;
  for (int i = 0; i < n; ++i) {
    const gtsam::Pose3 pose = cameraAt(-0.4 + 0.08 * i);
    const auto pts = scan(pose, true, 212, 120);
    points = pts.size();
    map.integrate(i * 0.5, pose, pts);
    total += map.lastIntegrationMs();
  }
  const auto& tm = map.lastTiming();
  std::printf(
      "[timing] %zu points per scan: %.1f ms per integration (mean of %d); last: rays %.1f, "
      "update %.1f, changes %.1f, maintenance %.1f ms (%zu endpoints, %zu free cells)\n",
      points, total / n, n, tm.rays_ms, tm.update_ms, tm.changes_ms, tm.maintenance_ms,
      tm.endpoints, tm.free_cells);
  EXPECT_LT(total / n, 200.0);  // loose: shared CI runners; the measured value is in the log
}

TEST(VoxelMap, ChangeStateStaysSmallInAStaticScene) {
  // Memory must not grow with every voxel a ray ever crossed (it did: ~700 MB/min on EuRoC).
  // A minute of scans of a static scene, the camera sweeping back and forth: almost no voxel
  // should hold change state at the end, and the stored scans are reduced.
  MappingConfig config;
  VoxelMap map(config);
  std::size_t raw = 0, tracked_mid = 0, free_cells = 0;
  for (int i = 0; i < 240; ++i) {
    const double x = -0.4 + 0.8 * std::abs(std::sin(i * 0.1));
    const auto pts = scan(cameraAt(x), false, 212, 120);
    raw += pts.size();
    map.integrate(i * 0.5, cameraAt(x), pts, i);
    if (i == 119) tracked_mid = map.trackedVoxels();
    free_cells = map.lastTiming().free_cells;
  }
  std::printf(
      "[memory] after 2 / 4 min: %zu / %zu voxels with change state (each scan touches "
      "%zu); tree %zu nodes (%.1f MB); stored points %zu of %zu\n",
      tracked_mid, map.trackedVoxels(), free_cells, map.treeNodes(), map.treeBytes() / 1e6,
      map.storedPoints(), raw);
  // Bounded: no growth with time in a static scene, and a small fraction of what one scan
  // touches (the old bookkeeping held every voxel ever touched).
  EXPECT_LT(map.trackedVoxels(), 1.3 * tracked_mid + 100);
  EXPECT_LT(map.trackedVoxels(), free_cells / 10);
  EXPECT_LT(map.storedPoints(), raw);
}

}  // namespace
}  // namespace kestrel
