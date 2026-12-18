// SPDX-License-Identifier: Apache-2.0
//
// Tests for place recognition, geometric loop verification and the pose graph.
//
// Images are synthesized with exact geometry: a textured plane seen by the nominal (ideal,
// rectified) stereo rig. A camera C seeing the plane n·X = d of a reference camera A images it
// through the plane-induced homography  H = K (R_CA + t_CA nᵀ / d) K⁻¹  (theory ch. 02), so the
// true relative pose of any rendered view is known exactly.

#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <random>

#include "kestrel/config.hpp"
#include "kestrel/loop/loop_closer.hpp"
#include "kestrel/loop/place_recognizer.hpp"
#include "synthetic_views.hpp"

namespace kestrel {
namespace {

namespace fs = std::filesystem;

using synthetic::makeScene;
using synthetic::render;
using synthetic::StereoView;
using synthetic::view;

class LoopClosureTest : public ::testing::Test {
 protected:
  void SetUp() override {
    rig_ = std::make_shared<StereoRig>(config_.camera);
    config_.loop_closure.synchronous = true;
    w_ = config_.camera.width;
    h_ = config_.camera.height;
  }
  Config config_;
  std::shared_ptr<StereoRig> rig_;
  int w_ = 0, h_ = 0;
};

TEST_F(LoopClosureTest, PlaceRecognizerFindsTheRightPlace) {
  // Vocabulary from a handful of scenes, database of 10 places, query = shifted view of place 3.
  auto orb = cv::ORB::create(500);
  std::vector<cv::Mat> training, place_desc;
  for (unsigned s = 0; s < 10; ++s) {
    std::vector<cv::KeyPoint> kp;
    cv::Mat d;
    orb->detectAndCompute(makeScene(w_, h_, 100 + s), cv::noArray(), kp, d);
    training.push_back(d);
    place_desc.push_back(d);
  }
  const fs::path voc =
      fs::temp_directory_path() / ("kestrel_voc_" + std::to_string(::getpid()) + ".fbow");
  trainFbowVocabulary(training, 8, 3, voc.string(), 2);
  auto recognizer = makeFbowPlaceRecognizer(voc.string());
  for (int i = 0; i < 10; ++i) recognizer->add(i, place_desc[i]);
  ASSERT_EQ(recognizer->size(), 10u);

  const cv::Mat shifted =
      render(makeScene(w_, h_, 103), *rig_,
             gtsam::Pose3(gtsam::Rot3::Ry(0.03), gtsam::Point3(0.1, 0, 0)), 3.0);
  std::vector<cv::KeyPoint> kp;
  cv::Mat q;
  orb->detectAndCompute(shifted, cv::noArray(), kp, q);
  const auto result = recognizer->query(q, 3, [](int id) { return id == 7; });
  ASSERT_FALSE(result.empty());
  EXPECT_EQ(result.front().id, 3);
  EXPECT_GT(result.front().score, 1.2 * result[1].score) << "the right place should stand out";
  for (const auto& c : result) EXPECT_NE(c.id, 7) << "excluded ids must not be returned";
  fs::remove(voc);
}

TEST_F(LoopClosureTest, VerificationRecoversRelativePose) {
  LoopCloser closer(config_.loop_closure, rig_, nullptr);
  const cv::Mat texture = makeScene(w_, h_, 7);
  const double depth = 3.0;
  const gtsam::Pose3 T_A_B(gtsam::Rot3::RzRyRx(0.01, -0.05, 0.02), gtsam::Point3(0.25, -0.05, 0.3));

  const StereoView a = view(texture, *rig_, gtsam::Pose3(), depth);
  const StereoView b = view(texture, *rig_, T_A_B, depth);
  const KeyframeFeatures fa = closer.describe(a.left, a.right);
  const KeyframeFeatures fb = closer.describe(b.left, b.right);
  ASSERT_GT(fa.with_depth, 100) << "stereo depth for ORB features";

  gtsam::Pose3 T_est;
  const int inliers = closer.verify(fa, fb, &T_est);
  ASSERT_GE(inliers, config_.loop_closure.min_inliers);
  const double t_err = (T_est.translation() - T_A_B.translation()).norm();
  const double r_err = gtsam::Rot3::Logmap(T_est.rotation().between(T_A_B.rotation())).norm();
  std::printf("[verify] %d inliers, translation error %.4f m, rotation error %.3f deg\n", inliers,
              t_err, r_err * 180 / M_PI);
  EXPECT_LT(t_err, 0.02);
  EXPECT_LT(r_err * 180 / M_PI, 0.5);

  // A different place must not verify.
  const StereoView other = view(makeScene(w_, h_, 99), *rig_, gtsam::Pose3(), depth);
  EXPECT_EQ(closer.verify(closer.describe(other.left, other.right), fb, &T_est), 0);
}

TEST_F(LoopClosureTest, PoseGraphRemovesInjectedDrift) {
  // Truth: 40 keyframes around a 4 m × 4 m square, ending where it started. Odometry: each step
  // has a small systematic error (0.057° yaw + 2 mm per step, i.e. about 1σ of the pose graph's
  // odometry noise) — the classic drift that makes the square fail to close.
  LoopCloser closer(config_.loop_closure, rig_, nullptr);
  std::vector<gtsam::Pose3> truth;
  for (int i = 0; i <= 40; ++i) {
    const int side = std::min(i / 10, 3), s = i - 10 * side;
    const double step = 0.4;
    gtsam::Point3 p;
    switch (side) {
      case 0:
        p = gtsam::Point3(s * step, 0, 0);
        break;
      case 1:
        p = gtsam::Point3(4, s * step, 0);
        break;
      case 2:
        p = gtsam::Point3(4 - s * step, 4, 0);
        break;
      default:
        p = gtsam::Point3(0, 4 - s * step, 0);
        break;
    }
    if (i == 40) p = gtsam::Point3(0, 0, 0);
    truth.emplace_back(gtsam::Rot3::Rz(M_PI / 2 * std::min(i / 10, 4)), p);
  }
  gtsam::Pose3 odom = truth[0];
  const gtsam::Pose3 drift(gtsam::Rot3::Rz(0.001), gtsam::Point3(0.002, 0, 0));
  for (int i = 0; i <= 40; ++i) {
    if (i > 0) odom = odom * truth[i - 1].between(truth[i]) * drift;
    closer.addKeyframe({i, static_cast<double>(i), odom, cv::Mat(), cv::Mat()});
  }
  const double error_before = (odom.translation() - truth[40].translation()).norm();

  // The loop: keyframe 40 is back at keyframe 0's pose (relative pose = identity). Despite the
  // large pre-optimization error it must be ACCEPTED (it is consistent once the drift is spread).
  EXPECT_TRUE(closer.addLoopConstraint(0, 40, truth[0].between(truth[40])));
  // A wrong loop (1 m off) contradicts the now-consistent graph and must be rejected.
  const gtsam::Pose3 wrong =
      truth[5].between(truth[25]) * gtsam::Pose3(gtsam::Rot3::Rz(0.1), gtsam::Point3(1.0, 0, 0));
  EXPECT_FALSE(closer.addLoopConstraint(5, 25, wrong));
  const auto poses = closer.keyframePoses();
  const gtsam::Pose3 corrected = std::get<2>(poses.back());
  const double error_after = (corrected.translation() - truth[40].translation()).norm();
  std::printf("[pose graph] end-point error %.3f m → %.3f m\n", error_before, error_after);
  EXPECT_GT(error_before, 0.1);
  // How far ONE loop pulls depends on the edge weights: the 40-edge odometry chain (2 mm/edge →
  // ~1.3 cm) is about as certain as the loop edge (5 cm), so the correction is partial. On real
  // data loops arrive every few keyframes and compound (docs/benchmarks.md).
  EXPECT_LT(error_after, 0.75 * error_before);
  // The correction is what the odometry frame needs: T_map_odom · T_odom_last = T_map_last.
  EXPECT_TRUE((closer.mapFromOdom() * odom).equals(corrected, 1e-6));
}

/// Records which stored keyframes each query may consider (what passes `exclude`).
class RecordingRecognizer final : public PlaceRecognizer {
 public:
  explicit RecordingRecognizer(std::vector<std::vector<int>>* allowed) : allowed_(allowed) {}
  void add(int id, const cv::Mat&) override { ids_.push_back(id); }
  std::vector<PlaceCandidate> query(const cv::Mat&, int,
                                    const std::function<bool(int)>& exclude) const override {
    std::vector<int> ok;
    for (const int id : ids_) {
      if (!exclude(id)) ok.push_back(id);
    }
    allowed_->push_back(ok);
    return {};  // no loop: only the candidate set is under test
  }
  double score(int, int) const override { return 1.0; }
  std::size_t size() const override { return ids_.size(); }
  void remove(int) override {}

 private:
  std::vector<int> ids_;
  std::vector<std::vector<int>>* allowed_;
};

TEST_F(LoopClosureTest, LocalSearchConsidersOnlyNearbyKeyframes) {
  // 30 keyframes 0.5 m apart along x, all looking the same way; local radius 1.6 m, so a query
  // sees its 3 predecessors (the 4th is 2 m away); every 5th query searches globally.
  // Only the query itself is "recent" (keyframes are 1 s apart): the recent past may match.
  config_.loop_closure.exclude_recent_s = 1e-3;
  config_.loop_closure.local_search_radius_m = 1.6;
  config_.loop_closure.local_search_global_every = 5;
  std::vector<std::vector<int>> allowed;
  LoopCloser closer(config_.loop_closure, rig_, std::make_unique<RecordingRecognizer>(&allowed));
  const cv::Mat texture = makeScene(w_, h_, 11);
  const StereoView images = view(texture, *rig_, gtsam::Pose3(), 3.0);
  for (int i = 0; i < 30; ++i) {
    closer.addKeyframe({i, static_cast<double>(i),
                        gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.5 * i, 0, 0)), images.left,
                        images.right});
  }
  closer.waitUntilIdle();
  ASSERT_EQ(allowed.size(), 29u);  // the first keyframe has no predecessor and does not query
  int global = 0;
  for (std::size_t q = 0; q < allowed.size(); ++q) {
    const int id = static_cast<int>(q) + 1;           // query keyframe
    if (static_cast<int>(allowed[q].size()) == id) {  // every earlier keyframe: global
      ++global;
      continue;
    }
    for (const int other : allowed[q]) EXPECT_LE(id - other, 3) << "query " << id;
    EXPECT_EQ(static_cast<int>(allowed[q].size()), std::min(id, 3)) << "query " << id;
  }
  EXPECT_GE(global, 5);  // every 5th (plus early queries that see everything anyway)

  // Off (radius 0): every query sees the whole past.
  config_.loop_closure.local_search_radius_m = 0.0;
  allowed.clear();
  LoopCloser global_closer(config_.loop_closure, rig_,
                           std::make_unique<RecordingRecognizer>(&allowed));
  for (int i = 0; i < 12; ++i) {
    global_closer.addKeyframe({i, static_cast<double>(i),
                               gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.5 * i, 0, 0)),
                               images.left, images.right});
  }
  global_closer.waitUntilIdle();
  for (std::size_t q = 0; q < allowed.size(); ++q) {
    EXPECT_EQ(allowed[q].size(), q + 1);
  }
}

}  // namespace
}  // namespace kestrel
