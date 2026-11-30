// SPDX-License-Identifier: Apache-2.0
//
// Lifelong mapping (M7, theory ch. 09) in a synthetic, multi-day world with exact geometry:
//   day 0  map 8 places: a wall 4 m away and, in front of its left part, an object at 2.5 m;
//   day 1–3 the objects at places 0–3 are REMOVED (we now see the wall where they were);
//           places 4–7 are unchanged; each day loads yesterday's map and saves it again;
//   day 4  a person stands 1.2 m in front of the camera at places 4–7 (OCCLUSION, not change).
// Expected: the removed objects' points are pruned within ≤ 3 revisits, static points survive,
// the person prunes nothing, and repeated views of unchanged places are culled from the map.

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>

#include "kestrel/config.hpp"
#include "kestrel/loop/loop_closer.hpp"
#include "kestrel/loop/place_recognizer.hpp"
#include "kestrel/map/keyframe_map.hpp"
#include "synthetic_views.hpp"

namespace kestrel {
namespace {

namespace fs = std::filesystem;
constexpr int kPlaces = 8;
constexpr double kWall = 4.0, kObject = 2.5, kPerson = 1.2, kDay = 86400.0;

class LifelongTest : public ::testing::Test {
 protected:
  void SetUp() override {
    config_.loop_closure.synchronous = true;
    rig_ = std::make_shared<StereoRig>(config_.camera);
    w_ = config_.camera.width;
    h_ = config_.camera.height;
    for (int p = 0; p < kPlaces; ++p) {
      walls_.push_back(synthetic::makeScene(w_, h_, 300 + p));
      objects_.push_back(synthetic::makeScene(w_, h_, 400 + p));
    }
    person_ = synthetic::makeScene(w_, h_, 999);
    auto orb = cv::ORB::create(config_.loop_closure.orb_features);
    std::vector<cv::Mat> training;
    for (int p = 0; p < kPlaces; ++p) {
      for (const cv::Mat* img : {&walls_[p], &objects_[p]}) {
        std::vector<cv::KeyPoint> kp;
        cv::Mat d;
        orb->detectAndCompute(*img, cv::noArray(), kp, d);
        training.push_back(d);
      }
    }
    vocabulary_ = (fs::temp_directory_path() /
                   ("kestrel_lifelong_voc_" + std::to_string(::getpid()) + ".fbow"))
                      .string();
    trainFbowVocabulary(training, 8, 3, vocabulary_, 2);
    map_path_ =
        (fs::temp_directory_path() / ("kestrel_lifelong_" + std::to_string(::getpid()) + ".yml.gz"))
            .string();
  }
  void TearDown() override {
    fs::remove(vocabulary_);
    fs::remove(map_path_);
  }

  /// A plane (texture at `depth`, seen head-on from the place's reference camera) composited
  /// over `canvas` where `region` (a rectangle of the reference view) is.
  void paint(cv::Mat* canvas, const cv::Mat& texture, const gtsam::Pose3& T_A_L, double depth,
             const cv::Rect& region) const {
    cv::Mat mask(h_, w_, CV_8UC1, cv::Scalar(0));
    mask(region).setTo(255);
    const cv::Mat img = synthetic::render(texture, *rig_, T_A_L, depth);
    const cv::Mat m = synthetic::render(mask, *rig_, T_A_L, depth);
    img.copyTo(*canvas, m > 200);  // the warp's border value is 128: only true inside counts
  }

  /// Stereo pair at place p from `offset` (left camera relative to the place's reference view).
  synthetic::StereoView place(int p, const gtsam::Pose3& offset, bool object, bool person) const {
    const gtsam::Pose3 T_L_R(gtsam::Rot3(), gtsam::Point3(rig_->baseline(), 0, 0));
    synthetic::StereoView v;
    for (int side = 0; side < 2; ++side) {
      const gtsam::Pose3 T = side == 0 ? offset : offset * T_L_R;
      cv::Mat img = synthetic::render(walls_[p], *rig_, T, kWall);
      if (object) paint(&img, objects_[p], T, kObject, cv::Rect(0, 0, w_ * 45 / 100, h_));
      if (person)
        paint(&img, person_, T, kPerson, cv::Rect(w_ * 35 / 100, h_ / 8, w_ / 4, h_ * 3 / 4));
      (side == 0 ? v.left : v.right) = img;
    }
    return v;
  }

  static gtsam::Pose3 placeCamera(int p) {
    return gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(5.0 * p, 0, 0));
  }

  /// One session ("day"): visit every place with three keyframes and return to place 0 (the
  /// "dock"), then save the map. Place 0 is seen first, before relocalization, so it only gets
  /// persistence evidence on the way back.
  LoopCloser* runDay(int day, bool load, const gtsam::Pose3& T_odom_world) {
    closer_ = std::make_unique<LoopCloser>(config_.loop_closure, rig_,
                                           makeFbowPlaceRecognizer(vocabulary_), config_.mapping);
    if (load) closer_->loadMap(loadKeyframeMap(map_path_), /*fixed=*/true);
    int id = 0;
    for (int step = 0; step <= kPlaces; ++step) {
      const int p = step % kPlaces;
      if (day == 0 && step == kPlaces) break;  // the map session does not return
      for (int k = 0; k < 3; ++k) {
        const double dx = day == 0 ? 0.05 * k : 0.1 + 0.03 * k;
        const gtsam::Pose3 offset(gtsam::Rot3::Ry(day == 0 ? 0.0 : 0.02 * k),
                                  gtsam::Point3(dx, 0.02 * (day > 0), 0.1 * (day > 0)));
        const bool object = p >= 4 || day == 0;  // removed from places 0–3 after day 0
        const bool person = day == 4 && p >= 4;
        const synthetic::StereoView v = place(p, offset, object, person);
        const gtsam::Pose3 T_world_body =
            placeCamera(p) * offset * rig_->bodyToRectifiedLeft().inverse();
        closer_->addKeyframe(
            {id, day * kDay + id * 0.5, T_odom_world * T_world_body, v.left, v.right});
        ++id;
      }
    }
    if (load) EXPECT_TRUE(closer_->relocalized()) << "day " << day << " did not relocalize";
    saveKeyframeMap(closer_->exportMap("day " + std::to_string(day)), map_path_);
    return closer_.get();
  }

  /// Day-0 map points by kind (object or wall, from their depth), alive vs. gone, at places
  /// [p0, p1). Alive = still usable in the saved map (its keyframe is not stale, it is not pruned).
  /// Keyframes of later sessions that carry features at place p (the map re-learning a place).
  static int newKeyframesAt(const KeyframeMap& map, int p) {
    int n = 0;
    for (const auto& k : map.keyframes) {
      const int place = static_cast<int>(std::lround(k.T_map_body.translation().x() / 5.0));
      n += k.session > 0 && !k.keypoints.empty() && place == p;
    }
    return n;
  }

  void count(const KeyframeMap& day0, const KeyframeMap& now, int p0, int p1, int* obj_alive,
             int* obj_total, int* wall_alive, int* wall_total) const {
    *obj_alive = *obj_total = *wall_alive = *wall_total = 0;
    for (const auto& k0 : day0.keyframes) {
      if (k0.session != 0 || k0.points.empty()) continue;
      const int p = static_cast<int>(k0.id / 3);  // day 0: 3 keyframes per place, in order
      if (p < p0 || p >= p1) continue;
      const MapKeyframe* k1 = nullptr;
      for (const auto& k : now.keyframes) {
        if (k.id == k0.id) k1 = &k;
      }
      ASSERT_NE(k1, nullptr);
      // Culled (a redundant view, dropped while unchanged): not a persistence question. Stale (its
      // scene has mostly gone): all its points have left the map — they count as not alive.
      if (k1->keypoints.empty() && !k1->stale) continue;
      for (std::size_t j = 0; j < k0.points.size(); ++j) {
        if (!hasDepth(k0.points[j])) continue;
        const bool on_object = k0.points[j].z < 0.5 * (kObject + kWall);
        bool alive = false;  // same keypoint still present in the later map?
        for (std::size_t i = 0; i < k1->keypoints.size() && !alive; ++i) {
          alive = k1->keypoints[i] == k0.keypoints[j] && hasDepth(k1->points[i]);
        }
        ++(on_object ? *obj_total : *wall_total);
        *(on_object ? obj_alive : wall_alive) += alive;
      }
    }
  }

  Config config_;
  std::shared_ptr<StereoRig> rig_;
  int w_ = 0, h_ = 0;
  std::vector<cv::Mat> walls_, objects_;
  cv::Mat person_;
  std::string vocabulary_, map_path_;
  std::unique_ptr<LoopCloser> closer_;
};

TEST_F(LifelongTest, DisparityIsDenseAndCorrect) {
  // The depth test needs depth almost everywhere: points over disparity holes only get the weaker
  // descriptor-only evidence. (StereoBM left ~35 % holes here; SGBM leaves only the left band
  // that the right camera cannot match within the search range.)
  const PersistenceObserver obs(config_.mapping, rig_);
  const auto v =
      place(0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.13, 0.02, 0.1)), false, false);
  const auto t0 = std::chrono::steady_clock::now();
  const cv::Mat d = obs.disparity(v.left, v.right);
  const double ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  const cv::Mat inner = d.colRange(d.cols / 8, d.cols);  // right of the stereo-blind band
  const cv::Mat valid = inner > 0.5f;
  const double coverage = static_cast<double>(cv::countNonZero(valid)) / inner.total();
  const double mean = cv::mean(inner, valid)[0];
  const double expected = rig_->focalLength() * rig_->baseline() / (kWall - 0.1);
  std::printf("[disparity] %.0f %% valid, mean %.2f px (wall: %.2f px), %.0f ms\n", 100 * coverage,
              mean, expected, ms);
  EXPECT_GT(coverage, 0.9);
  EXPECT_NEAR(mean, expected, 0.5);
}

TEST_F(LifelongTest, RemovedObjectsArePrunedOcclusionIsNot) {
  config_.mapping.cull_distance_m = 0.0;  // day 0 keeps all its keyframes (counted below)
  runDay(0, false, gtsam::Pose3());
  const KeyframeMap day0 = loadKeyframeMap(map_path_);
  config_.mapping.cull_distance_m = 0.3;

  // Each day's odometry frame is offset from the map by a yaw and a translation: a VIO frame is
  // always gravity-aligned, which the pose graph's attitude factors rely on (a tilted offset
  // here once made them fight the synthetic odometry; see test_keyframe_map for that case).
  const gtsam::Pose3 T_odom_world(gtsam::Rot3::RzRyRx(0.0, 0.0, 0.8), gtsam::Point3(2, -1, 0.3));
  int oa, ot, wa, wt;
  for (int day = 1; day <= 3; ++day) {
    const LoopCloser* c = runDay(day, true, T_odom_world);
    const PersistenceStats s = c->persistenceStats();
    count(day0, loadKeyframeMap(map_path_), 0, 4, &oa, &ot, &wa, &wt);
    std::printf(
        "[day %d] observations: %d detected, %d missed, %d seen through, %d occluded, "
        "%d pruned; %zu loops | changed places: object points %d/%d usable, wall "
        "points %d/%d\n",
        day, s.detected, s.missed, s.seen_through, s.occluded, s.pruned, c->loops().size(), oa, ot,
        wa, wt);
  }
  ASSERT_GT(ot, 50);
  // Measured: 89 % gone after 3 revisits. Most of the rest lie in the left image band where stereo
  // has no depth (the right camera cannot see there at short range), so they only get the weaker
  // descriptor-only evidence and need a few more revisits.
  EXPECT_LE(oa, ot * 15 / 100) << "≥ 85 % of the removed objects' points gone within 3 revisits";
  // The wall behind each removed object is now mapped by the new sessions' keyframes (their
  // views were "changed", so they are never culled): the map grew into the new configuration.
  const KeyframeMap after = loadKeyframeMap(map_path_);
  for (int p = 0; p < 4; ++p) {
    EXPECT_GE(newKeyframesAt(after, p), 1) << "changed place " << p << " not re-mapped";
  }
  int uoa, uot, uwa, uwt;
  count(day0, loadKeyframeMap(map_path_), 4, 8, &uoa, &uot, &uwa, &uwt);
  std::printf("[day 3] unchanged places: objects %d/%d alive, walls %d/%d alive\n", uoa, uot, uwa,
              uwt);
  EXPECT_GE(uoa + uwa, (uot + uwt) * 97 / 100) << "unchanged places keep their points";

  // Map size: day 1–3 keyframes at unchanged places repeat day 0's view and are culled.
  const KeyframeMap after3 = loadKeyframeMap(map_path_);
  int with_features = 0;
  for (const auto& k : after3.keyframes) with_features += !k.points.empty();
  std::printf("[map] %zu keyframes, %d with features, sessions:", after3.keyframes.size(),
              with_features);
  for (const auto& s : after3.sessions) {
    std::printf(" [%s: +%d points, %d pruned, %d culled]", s.name.c_str(), s.points_added,
                s.points_pruned, s.keyframes_culled);
  }
  std::printf("\n");
  EXPECT_GE(after3.sessions.back().keyframes_culled, 12) << "unchanged views (places 4–7) culled";

  // Day 4: a person in front at places 4–7 occludes points; occlusion is not disappearance.
  const LoopCloser* c4 = runDay(4, true, T_odom_world);
  const PersistenceStats s4 = c4->persistenceStats();
  int a4, t4, b4, u4;
  count(day0, loadKeyframeMap(map_path_), 4, 8, &a4, &t4, &b4, &u4);
  std::printf(
      "[day 4] person in front: %d occluded, %d pruned | unchanged places: objects %d/%d, "
      "walls %d/%d alive\n",
      s4.occluded, s4.pruned, a4, t4, b4, u4);
  EXPECT_GT(s4.occluded, 50) << "the person must be recognized as occlusion";
  EXPECT_GE(a4 + b4, uoa + uwa - (uot + uwt) / 100) << "occlusion must not prune";
}

}  // namespace
}  // namespace kestrel
