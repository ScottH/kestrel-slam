// SPDX-License-Identifier: Apache-2.0
//
// Tests for maps across sessions (M6): the map file round trip is bit-exact, and a second
// session whose odometry frame is offset by an unknown rotation and translation relocalizes in
// the first session's map, recovers that offset, and merges into one consistent map.
// Images are synthetic stereo views of textured planes with exact geometry (synthetic_views.hpp).

#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <opencv2/features2d.hpp>

#include "synthetic_views.hpp"
#include "turkey/config.hpp"
#include "turkey/loop/loop_closer.hpp"
#include "turkey/loop/place_recognizer.hpp"
#include "turkey/map/keyframe_map.hpp"

namespace turkey {
namespace {

namespace fs = std::filesystem;
constexpr int kPlaces = 8;
constexpr double kDepth = 3.0;

class KeyframeMapTest : public ::testing::Test {
 protected:
  void SetUp() override {
    config_.loop_closure.synchronous = true;
    rig_ = std::make_shared<StereoRig>(config_.camera);
    w_ = config_.camera.width;
    h_ = config_.camera.height;
    for (int p = 0; p < kPlaces; ++p) textures_.push_back(synthetic::makeScene(w_, h_, 200 + p));
    // A vocabulary from the places' own ORB descriptors (as train_vocabulary does on datasets).
    auto orb = cv::ORB::create(config_.loop_closure.orb_features);
    std::vector<cv::Mat> training;
    for (const auto& t : textures_) {
      std::vector<cv::KeyPoint> kp;
      cv::Mat d;
      orb->detectAndCompute(t, cv::noArray(), kp, d);
      training.push_back(d);
    }
    vocabulary_ =
        (fs::temp_directory_path() / ("turkey_map_voc_" + std::to_string(::getpid()) + ".fbow"))
            .string();
    trainFbowVocabulary(training, 8, 3, vocabulary_, 2);
  }
  void TearDown() override { fs::remove(vocabulary_); }

  /// World pose of the camera that sees place p head-on (places side by side, 3 m apart).
  static gtsam::Pose3 placeCamera(int p) {
    return gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3.0 * p, 0, 0));
  }

  /// One keyframe looking at place p from `offset` (camera frame of the place's reference view).
  KeyframeInput keyframe(int id, double t, int p, const gtsam::Pose3& offset,
                         const gtsam::Pose3& T_odom_world, gtsam::Pose3* T_world_body) const {
    const synthetic::StereoView v = synthetic::view(textures_[p], *rig_, offset, kDepth);
    const gtsam::Pose3& T_B_C = rig_->bodyToRectifiedLeft();
    *T_world_body = placeCamera(p) * offset * T_B_C.inverse();
    return KeyframeInput{id, t, T_odom_world * *T_world_body, v.left, v.right};
  }

  Config config_;
  std::shared_ptr<StereoRig> rig_;
  int w_ = 0, h_ = 0;
  std::vector<cv::Mat> textures_;
  std::string vocabulary_;
};

TEST_F(KeyframeMapTest, SaveLoadIsBitExactAndSecondSessionRelocalizes) {
  // Session B's odometry frame below is TILTED against session A's (roll/pitch offset): a general
  // SE(3) relocalization test. A real VIO frame is always gravity-aligned, which the pose
  // graph's attitude factors assume, so they are off here.
  config_.loop_closure.attitude_sigma = 0.0;
  // --- Session A: two keyframes per place, perfect odometry (odom A = world).
  LoopCloser a(config_.loop_closure, rig_, makeFbowPlaceRecognizer(vocabulary_));
  int id = 0;
  for (int p = 0; p < kPlaces; ++p) {
    for (const double dx : {0.0, 0.05}) {
      gtsam::Pose3 truth;
      a.addKeyframe(keyframe(id, id * 0.5, p, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(dx, 0, 0)),
                             gtsam::Pose3(), &truth));
      ++id;
    }
  }
  const KeyframeMap map_a = a.exportMap("session A");
  ASSERT_EQ(map_a.keyframes.size(), static_cast<std::size_t>(2 * kPlaces));
  ASSERT_EQ(map_a.sessions.size(), 1u);
  EXPECT_EQ(map_a.edges.size(), static_cast<std::size_t>(2 * kPlaces - 1));  // odometry chain

  // --- Round trip through a file: bit-exact.
  const std::string path =
      (fs::temp_directory_path() / ("turkey_map_" + std::to_string(::getpid()) + ".yml.gz"))
          .string();
  saveKeyframeMap(map_a, path);
  const KeyframeMap loaded = loadKeyframeMap(path);
  std::printf("[map] %zu keyframes, %zu edges, file %.1f kB\n", loaded.keyframes.size(),
              loaded.edges.size(), fs::file_size(path) / 1e3);
  EXPECT_TRUE(identical(map_a, loaded)) << "save → load must reproduce every bit";
  fs::remove(path);

  // --- Session B: same places, slightly different viewpoints, odometry in an unknown frame.
  const gtsam::Pose3 T_oB_world(gtsam::Rot3::RzRyRx(0.05, -0.03, 1.2),
                                gtsam::Point3(5.0, -3.0, 0.5));
  LoopCloser b(config_.loop_closure, rig_, makeFbowPlaceRecognizer(vocabulary_));
  b.loadMap(loaded, /*fixed=*/true);
  EXPECT_FALSE(b.relocalized());
  EXPECT_EQ(b.session(), 1);
  std::vector<gtsam::Pose3> truth_b;
  id = 0;
  int relocalized_at = -1;
  for (int p = 0; p < 3; ++p) {
    for (int k = 0; k < 3; ++k) {
      const gtsam::Pose3 offset(gtsam::Rot3::Ry(0.02 * k),
                                gtsam::Point3(0.1 + 0.03 * k, 0.02, 0.1));
      gtsam::Pose3 truth;
      b.addKeyframe(keyframe(id, 100.0 + id * 0.5, p, offset, T_oB_world, &truth));
      truth_b.push_back(truth);
      if (relocalized_at < 0 && b.relocalized()) relocalized_at = id;
      ++id;
    }
  }
  ASSERT_TRUE(b.relocalized()) << "session B never relocalized";
  std::printf("[reloc] relocalized at keyframe %d of session B\n", relocalized_at);
  // Keyframes are 0.5 s apart and the two agreeing matches must be ≥ 1 s apart.
  EXPECT_LE(relocalized_at, 5);

  // The recovered map ← odom is the inverse of the unknown offset.
  const gtsam::Pose3 err = b.mapFromOdom().between(T_oB_world.inverse());
  const double t_err = err.translation().norm();
  const double r_err = gtsam::Rot3::Logmap(err.rotation()).norm() * 180 / M_PI;
  std::printf("[reloc] map ← odom error %.4f m, %.3f deg\n", t_err, r_err);
  EXPECT_LT(t_err, 0.02);
  EXPECT_LT(r_err, 0.5);

  // Session B's keyframes in the map frame match the truth; the old map is untouched (fixed).
  const auto poses = b.keyframePoses();
  ASSERT_EQ(poses.size(), truth_b.size());
  double worst = 0;
  for (std::size_t i = 0; i < poses.size(); ++i) {
    worst =
        std::max(worst, (std::get<2>(poses[i]).translation() - truth_b[i].translation()).norm());
    EXPECT_EQ(std::get<0>(poses[i]), kSessionIdStride + static_cast<int>(i));
  }
  std::printf("[reloc] worst keyframe position error in the map frame %.4f m\n", worst);
  EXPECT_LT(worst, 0.03);

  const KeyframeMap merged = b.exportMap("session B");
  EXPECT_EQ(merged.sessions.size(), 2u);
  EXPECT_EQ(merged.keyframes.size(), map_a.keyframes.size() + truth_b.size());
  int loop_edges = 0;
  for (const auto& e : merged.edges) loop_edges += e.loop;
  EXPECT_GE(loop_edges, 2) << "the two relocalization matches are kept as loop edges";
  for (const auto& k : merged.keyframes) {
    if (k.session == 0) {
      const auto& before = map_a.keyframes[static_cast<std::size_t>(k.id)];
      EXPECT_LT((k.T_map_body.translation() - before.T_map_body.translation()).norm(), 1e-3);
    }
  }

  // --- Session C: localization only. Same relocalization and map ← odom, but the map is frozen:
  // every match is against session A's keyframes, and it cannot be saved.
  MappingConfig frozen = config_.mapping;
  frozen.localization_only = true;
  LoopCloser c(config_.loop_closure, rig_, makeFbowPlaceRecognizer(vocabulary_), frozen);
  c.loadMap(loaded, /*fixed=*/true);
  EXPECT_TRUE(c.frozen());
  id = 0;
  for (int p = 0; p < 3; ++p) {
    for (int k = 0; k < 3; ++k) {
      const gtsam::Pose3 offset(gtsam::Rot3::Ry(0.02 * k),
                                gtsam::Point3(0.1 + 0.03 * k, 0.02, 0.1));
      gtsam::Pose3 truth;
      c.addKeyframe(keyframe(id, 100.0 + id * 0.5, p, offset, T_oB_world, &truth));
      ++id;
    }
  }
  ASSERT_TRUE(c.relocalized()) << "localization only: never relocalized";
  const gtsam::Pose3 err_c = c.mapFromOdom().between(T_oB_world.inverse());
  std::printf("[localization only] map ← odom error %.4f m\n", err_c.translation().norm());
  EXPECT_LT(err_c.translation().norm(), 0.02);
  for (const auto& loop : c.loops()) EXPECT_LT(loop.match_id, kSessionIdStride) << "map only";
  EXPECT_THROW(c.exportMap("session C"), std::runtime_error);
}

TEST(KeyframeMap, RejectsUnknownFilesAndVersions) {
  const fs::path dir = fs::temp_directory_path();
  const std::string missing = (dir / "turkey_no_such_map.yml.gz").string();
  EXPECT_THROW(loadKeyframeMap(missing), std::runtime_error);
  KeyframeMap map;
  map.version = kKeyframeMapVersion + 1;  // a future format
  const std::string path =
      (dir / ("turkey_future_" + std::to_string(::getpid()) + ".yml")).string();
  saveKeyframeMap(map, path);
  EXPECT_THROW(loadKeyframeMap(path), std::runtime_error);
  std::ofstream(path) << "%YAML:1.0\nsomething: else\n";
  EXPECT_THROW(loadKeyframeMap(path), std::runtime_error);
  fs::remove(path);
}

// Maps saved before the rename carry the old format name; they must keep loading.
TEST(KeyframeMap, LoadsMapsSavedUnderTheOldName) {
  KeyframeMap map;
  map.version = kKeyframeMapVersion;
  const std::string path =
      (fs::temp_directory_path() / ("turkey_legacy_" + std::to_string(::getpid()) + ".yml"))
          .string();
  saveKeyframeMap(map, path);
  std::string text;
  {
    std::ifstream in(path);
    text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  const std::string current = "format: turkey-keyframe-map";
  const std::string legacy = "format: kestrel-keyframe-map";  // LEGACY-NAME
  const auto at = text.find(current);
  ASSERT_NE(at, std::string::npos);
  text.replace(at, current.size(), legacy);
  std::ofstream(path) << text;
  EXPECT_NO_THROW(loadKeyframeMap(path));
  fs::remove(path);
}

}  // namespace
}  // namespace turkey
