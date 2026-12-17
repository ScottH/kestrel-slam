// SPDX-License-Identifier: Apache-2.0
//
// The whole odometry (images → front end → estimator) on synthetic stereo images: a textured wall
// seen from the exact trajectory of test/sim_world.hpp, with its IMU stream. Checks the pipelined
// mode (estimator.pipelined): deterministic, every frame answered in order, as accurate as the
// sequential mode.

#include <gtest/gtest.h>

#include <cstdio>
#include <vector>

#include "kestrel/config.hpp"
#include "kestrel/odometry.hpp"
#include "sim_world.hpp"
#include "synthetic_views.hpp"

namespace kestrel {
namespace {

struct Estimate {
  double t;
  bool initialized, keyframe;
  gtsam::Pose3 pose;
};

class OdometryTest : public ::testing::Test {
 protected:
  void SetUp() override {
    opt_.duration_s = 4.0;
    opt_.speed_mps = 0.3;       // 0.1 rad/s around the circle: the wall stays in view
    opt_.stops = {{0.0, 1.0}};  // a static start, as the odometry initializes from one
    opt_.stop_ramp_s = 0.5;
    world_ = std::make_unique<sim::SimWorld>(config_, opt_);
    rig_ = std::make_unique<StereoRig>(config_.camera);
    texture_ = synthetic::makeScene(config_.camera.width, config_.camera.height, 7);
  }

  /// Runs the odometry over the world's frames as run_vio / the ROS node drive it.
  std::vector<Estimate> run(bool pipelined) const {
    Config config = config_;
    config.estimator.pipelined = pipelined;
    VisualInertialOdometry vio(config);
    const gtsam::Pose3 T_body_left(config.camera.T_imu_left);
    // The wall: a plane `wall_distance_m` in front of the left camera at t = 0 (camera A).
    const gtsam::Pose3 T_world_A = world_->truth(0.0).pose() * T_body_left;
    std::vector<Estimate> out;
    const auto record = [&out](const std::optional<FrameResult>& r) {
      if (!r) return;
      const auto& o = r->odometry;
      out.push_back({r->t, o.initialized, o.is_keyframe, o.state.pose()});
    };
    std::size_t next_imu = 0;
    const auto& imu = world_->imu();
    for (const auto& f : world_->frames()) {
      while (next_imu < imu.size() && imu[next_imu].t <= f.t + 0.02) vio.addImu(imu[next_imu++]);
      const gtsam::Pose3 T_A_L = T_world_A.inverse() * world_->truth(f.t).pose() * T_body_left;
      const auto images = synthetic::view(texture_, *rig_, T_A_L, opt_.wall_distance_m);
      if (!vio.track(f.t, images.left, images.right)) continue;
      if (vio.started()) record(vio.collect());
      vio.start();
      if (!vio.pipelined()) record(vio.collect());
    }
    if (vio.started()) record(vio.collect());
    return out;
  }

  /// Error of the final position relative to the first estimate (the estimate's world frame has
  /// its own origin and yaw).
  double finalError(const std::vector<Estimate>& run) const {
    const auto& first = run.front();
    const auto& last = run.back();
    const gtsam::Point3 est = first.pose.inverse() * last.pose.translation();
    const gtsam::Pose3 truth0 = world_->truth(first.t).pose();
    const gtsam::Point3 truth = truth0.inverse() * world_->truth(last.t).pose().translation();
    return (est - truth).norm();
  }

  Config config_;
  sim::SimOptions opt_;
  std::unique_ptr<sim::SimWorld> world_;
  std::unique_ptr<StereoRig> rig_;
  cv::Mat texture_;
};

TEST_F(OdometryTest, PipelinedIsDeterministicAndAnswersEveryFrame) {
  const auto seq = run(false);
  const auto a = run(true);
  const auto b = run(true);
  std::printf("frames %zu | final position error: sequential %.3f m, pipelined %.3f m\n",
              seq.size(), finalError(seq), finalError(a));

  // Every frame gets its result, in order, in both modes.
  ASSERT_EQ(a.size(), seq.size());
  ASSERT_EQ(seq.size(), world_->frames().size());
  int keyframes = 0;
  for (std::size_t i = 0; i < seq.size(); ++i) {
    EXPECT_EQ(a[i].t, seq[i].t);
    keyframes += a[i].keyframe;
  }
  EXPECT_GT(keyframes, 10);
  ASSERT_TRUE(seq.front().initialized && a.front().initialized);

  // Deterministic: the worker thread changes when things run, never the result.
  ASSERT_EQ(a.size(), b.size());
  for (std::size_t i = 0; i < a.size(); ++i) {
    EXPECT_EQ(a[i].keyframe, b[i].keyframe);
    EXPECT_TRUE(a[i].pose.equals(b[i].pose, 0.0)) << "frame " << i;
  }

  // Feedback one frame late costs no accuracy: ~7 cm after 0.8 m either way (one textured plane
  // is weak geometry; this guards against gross breakage, the regression suite does the rest).
  EXPECT_LT(finalError(seq), 0.15);
  EXPECT_LT(finalError(a), 0.15);
  EXPECT_NEAR(finalError(a), finalError(seq), 0.02);
}

TEST_F(OdometryTest, SequentialStepsEqualAddStereo) {
  // track/start/collect in a row is exactly addStereo().
  Config config = config_;
  VisualInertialOdometry vio(config);
  const auto steps = run(false);
  std::vector<Estimate> whole;
  const gtsam::Pose3 T_body_left(config.camera.T_imu_left);
  const gtsam::Pose3 T_world_A = world_->truth(0.0).pose() * T_body_left;
  std::size_t next_imu = 0;
  const auto& imu = world_->imu();
  for (const auto& f : world_->frames()) {
    while (next_imu < imu.size() && imu[next_imu].t <= f.t + 0.02) vio.addImu(imu[next_imu++]);
    const gtsam::Pose3 T_A_L = T_world_A.inverse() * world_->truth(f.t).pose() * T_body_left;
    const auto images = synthetic::view(texture_, *rig_, T_A_L, opt_.wall_distance_m);
    if (const auto o = vio.addStereo(f.t, images.left, images.right)) {
      whole.push_back({f.t, o->initialized, o->is_keyframe, o->state.pose()});
    }
  }
  ASSERT_EQ(whole.size(), steps.size());
  for (std::size_t i = 0; i < whole.size(); ++i) {
    EXPECT_TRUE(whole[i].pose.equals(steps[i].pose, 0.0)) << "frame " << i;
  }
}

}  // namespace
}  // namespace kestrel
