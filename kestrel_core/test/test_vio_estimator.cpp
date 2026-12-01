// SPDX-License-Identifier: Apache-2.0
//
// End-to-end tests of the VIO estimator in a synthetic world (test/sim_world.hpp): exact ground
// truth, realistic IMU noise and biases, pixel noise, mono-only observations and gross outliers.
// Measured numbers are printed so regressions are visible in the test log, not just pass/fail.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <unordered_set>

#include "kestrel/config.hpp"
#include "kestrel/estimator/keyframe_covariance.hpp"
#include "kestrel/estimator/vio_estimator.hpp"
#include "sim_world.hpp"

namespace kestrel {
namespace {

struct RunResult {
  double rmse_position = 0, final_position_error = 0, final_yaw_error_deg = 0, path_length = 0;
  double accel_bias_error = 0, gyro_bias_error = 0;
  gtsam::Vector3 gyro_bias_error_axes = gtsam::Vector3::Zero();  ///< body x, y (= vertical), z
  double mean_gyro_bias_error_late = 0;  ///< averaged over the second half of the run
  int keyframes = 0, resets = 0, outliers_reported = 0;
  double mean_solve_ms = 0;
  gtsam::Pose3 final_pose;
};

RunResult runEstimator(const Config& config, const sim::SimWorld& world, bool init_from_truth,
                       std::unordered_set<int>* reported = nullptr) {
  auto rig = std::make_shared<StereoRig>(config.camera);
  VioEstimator estimator(config, rig);
  if (init_from_truth) {
    // True pose and velocity, but unknown (zero) biases: the estimator must find them.
    estimator.initialize(0.0, world.truth(0.0), gtsam::imuBias::ConstantBias());
  }
  RunResult r;
  double sq = 0, solve_ms = 0, late_sum = 0;
  int n = 0, late_n = 0;
  const double t_half = world.frames().back().t / 2;
  gtsam::Point3 last = world.truth(0).position();
  for (const auto& frame : world.frames()) {
    const auto out = estimator.process(frame, world.imu());
    if (!out.initialized) continue;
    r.keyframes += out.is_keyframe;
    r.resets += out.reset;
    r.outliers_reported += static_cast<int>(out.outlier_ids.size());
    if (reported) reported->insert(out.outlier_ids.begin(), out.outlier_ids.end());
    if (out.is_keyframe) solve_ms += out.solve_ms;
    const gtsam::NavState truth = world.truth(frame.t);
    const double e = (out.state.position() - truth.position()).norm();
    sq += e * e;
    ++n;
    r.path_length += (truth.position() - last).norm();
    last = truth.position();
    r.final_position_error = e;
    r.final_yaw_error_deg =
        std::abs(gtsam::Rot3::Logmap(truth.attitude().between(out.state.attitude())).z()) * 180 /
        M_PI;
    r.final_pose = out.state.pose();
    r.accel_bias_error = (out.bias.accelerometer() - world.trueBias().accelerometer()).norm();
    r.gyro_bias_error = (out.bias.gyroscope() - world.trueBias().gyroscope()).norm();
    r.gyro_bias_error_axes = out.bias.gyroscope() - world.trueBias().gyroscope();
    if (frame.t > t_half) {
      late_sum += r.gyro_bias_error;
      ++late_n;
    }
  }
  r.rmse_position = n ? std::sqrt(sq / n) : 1e9;
  r.mean_solve_ms = r.keyframes ? solve_ms / r.keyframes : 0;
  r.mean_gyro_bias_error_late = late_n ? late_sum / late_n : 1e9;
  return r;
}

void print(const char* name, const RunResult& r) {
  std::printf(
      "[%s] path %.1f m | RMSE %.3f m | final %.3f m (%.2f %% of path), yaw %.2f deg | "
      "bias err acc %.4f gyr %.5f | %d keyframes, %d resets, %d outliers | solve %.1f ms\n",
      name, r.path_length, r.rmse_position, r.final_position_error,
      100.0 * r.final_position_error / std::max(r.path_length, 1e-9), r.final_yaw_error_deg,
      r.accel_bias_error, r.gyro_bias_error, r.keyframes, r.resets, r.outliers_reported,
      r.mean_solve_ms);
  std::printf("[%s] mean gyro bias error over 2nd half: %.5f rad/s\n", name,
              r.mean_gyro_bias_error_late);
  std::printf("[%s] gyro bias error per body axis: x %+.5f  y %+.5f  z %+.5f rad/s\n", name,
              r.gyro_bias_error_axes.x(), r.gyro_bias_error_axes.y(), r.gyro_bias_error_axes.z());
}

TEST(VioEstimator, StaticStartAlignsGravityAndStaysPut) {
  Config config;
  sim::SimOptions opt;
  opt.duration_s = 3.0;
  opt.speed_mps = 0.0;                                     // not moving at all
  opt.extra_tilt = gtsam::Rot3::RzRyRx(0.06, -0.09, 0.0);  // ~3-5° roll/pitch
  const sim::SimWorld world(config, opt);

  auto rig = std::make_shared<StereoRig>(config.camera);
  VioEstimator estimator(config, rig);
  VioEstimator::Output out;
  gtsam::Point3 first_position;
  bool have_first = false;
  for (const auto& frame : world.frames()) {
    out = estimator.process(frame, world.imu());
    if (out.initialized && !have_first) {
      first_position = out.state.position();
      have_first = true;
    }
  }
  ASSERT_TRUE(out.initialized);
  // Gravity direction in the body frame must match the truth (yaw is arbitrary).
  const gtsam::Unit3 up_est = out.state.attitude().unrotate(gtsam::Unit3(0, 0, 1));
  const gtsam::Unit3 up_true = world.truth(out.t).attitude().unrotate(gtsam::Unit3(0, 0, 1));
  const double tilt_error_deg = std::acos(std::clamp(up_est.dot(up_true), -1.0, 1.0)) * 180 / M_PI;
  const double drift = (out.state.position() - first_position).norm();
  std::printf("[static] tilt error %.3f deg, drift %.4f m, gyro bias error %.5f rad/s\n",
              tilt_error_deg, drift, (out.bias.gyroscope() - world.trueBias().gyroscope()).norm());
  EXPECT_LT(tilt_error_deg, 0.5);
  EXPECT_LT(drift, 0.02);
}

TEST(VioEstimator, CircleTrajectoryAccuracy) {
  Config config;
  sim::SimOptions opt;  // 20 s around a 3 m circle at 1 m/s
  const sim::SimWorld world(config, opt);
  const RunResult r = runEstimator(config, world, true);
  print("circle", r);
  EXPECT_EQ(r.resets, 0);
  EXPECT_LT(r.final_position_error, 0.01 * r.path_length) << "drift above 1 % of path length";
  EXPECT_LT(r.final_yaw_error_deg, 1.0);
  // Starting from zero, the gyro bias error is |b_g| ≈ 0.0037 rad/s. The latest keyframe's
  // estimate fluctuates (a single snapshot is noisy), so judge the average over the second half.
  EXPECT_LT(r.mean_gyro_bias_error_late, 0.5 * world.trueBias().gyroscope().norm())
      << "gyro bias not estimated";
}

TEST(VioEstimator, CovarianceShowsWhatVioCanAndCannotObserve) {
  // VIO observes roll and pitch through gravity; position and yaw are unobservable (theory
  // ch. 06), so their uncertainty must grow with travel while tilt stays bounded. The covariance
  // must be symmetric positive definite and consistent with the actual error, and taking the
  // snapshots must not change the estimate.
  Config config;
  sim::SimOptions opt;  // 20 s around a 3 m circle at 1 m/s
  const sim::SimWorld world(config, opt);
  auto rig = std::make_shared<StereoRig>(config.camera);
  VioEstimator estimator(config, rig);
  estimator.initialize(0.0, world.truth(0.0), gtsam::imuBias::ConstantBias());
  struct Sigma {
    double t, tilt_deg, yaw_deg, position_m, position_error_m;
  };
  std::vector<Sigma> sigmas;
  std::vector<double> cost_ms;
  int keyframes = 0;
  gtsam::Pose3 final_pose;
  for (const auto& frame : world.frames()) {
    const auto out = estimator.process(frame, world.imu());
    final_pose = out.state.pose();
    if (!out.is_keyframe || ++keyframes % 5 != 0) continue;
    const auto input = estimator.covarianceInput();
    ASSERT_TRUE(input.has_value());
    const auto cov = computeKeyframeCovariance(*input);
    ASSERT_TRUE(cov.has_value());
    cost_ms.push_back(cov->compute_ms);
    const gtsam::Matrix& C = cov->full;
    ASSERT_EQ(C.rows(), 15);
    EXPECT_LT((C - C.transpose()).norm(), 1e-9 * C.norm());
    EXPECT_GT(Eigen::SelfAdjointEigenSolver<gtsam::Matrix>(C).eigenvalues().minCoeff(), 0.0);
    // Rotation uncertainty in world axes: x/y = tilt, z = yaw.
    const gtsam::Matrix3 R = out.state.attitude().matrix();
    const gtsam::Matrix3 Cw = R * C.topLeftCorner<3, 3>() * R.transpose();
    const gtsam::Matrix3 Cp = R * C.block<3, 3>(3, 3) * R.transpose();
    sigmas.push_back({frame.t, std::sqrt(std::max(Cw(0, 0), Cw(1, 1))) * 180 / M_PI,
                      std::sqrt(Cw(2, 2)) * 180 / M_PI, std::sqrt(Cp.trace()),
                      (out.state.position() - world.truth(frame.t).position()).norm()});
  }
  ASSERT_GT(sigmas.size(), 20u);
  std::sort(cost_ms.begin(), cost_ms.end());
  std::printf(
      "[covariance] cost per snapshot (off the tracking thread): median %.1f ms, "
      "max %.1f ms\n",
      cost_ms[cost_ms.size() / 2], cost_ms.back());
  const Sigma& early = sigmas[sigmas.size() / 10];
  const Sigma& late = sigmas.back();
  std::printf("[covariance] t=%.1f s: tilt %.3f°, yaw %.3f°, position %.4f m (error %.4f m)\n",
              early.t, early.tilt_deg, early.yaw_deg, early.position_m, early.position_error_m);
  std::printf("[covariance] t=%.1f s: tilt %.3f°, yaw %.3f°, position %.4f m (error %.4f m)\n",
              late.t, late.tilt_deg, late.yaw_deg, late.position_m, late.position_error_m);
  // Nothing in VIO measures absolute yaw: it can never be known better than the initial prior
  // (σ 0.01 rad = 0.573°). Below it, the estimator would be inventing information (it did, while
  // every landmark had a world-frame prior; see VioEstimator::addVisualFactors).
  for (const auto& s : sigmas) {
    ASSERT_GT(s.yaw_deg, 0.99 * 0.573) << "yaw σ below its prior at t=" << s.t;
  }
  // Over 20 s with a well-observed gyro bias the growth is small (the true yaw error is ~0.1°).
  EXPECT_GT(late.yaw_deg, early.yaw_deg) << "yaw is unobservable: its σ must grow";
  EXPECT_GT(late.position_m, 1.2 * early.position_m) << "position σ must grow";
  EXPECT_LT(late.tilt_deg, 2.0 * early.tilt_deg + 0.01) << "tilt is observable: σ bounded";
  EXPECT_LT(late.tilt_deg, late.yaw_deg) << "tilt better known than yaw";
  // Consistent: the actual position error is within 3σ at most keyframes.
  const auto inside = std::count_if(sigmas.begin(), sigmas.end(), [](const Sigma& s) {
    return s.position_error_m < 3.0 * s.position_m;
  });
  EXPECT_GT(static_cast<double>(inside) / sigmas.size(), 0.9);
  // Read-only: the estimate is identical to a run without snapshots.
  EXPECT_TRUE(runEstimator(config, world, true).final_pose.equals(final_pose, 0.0));
}

namespace {

struct StopRun {
  int false_still = 0;     ///< frames flagged still while the body moved
  int detected_still = 0;  ///< frames flagged still while stopped
  int stopped_frames = 0;
  int keyframes_stopped = 0;       ///< keyframes added while stopped
  double drift_while_stopped = 0;  ///< largest estimated motion during the stop [m]
  double final_error = 0;
};

StopRun runStopAndGo(const Config& config, const sim::SimWorld& world, double stop_start,
                     double stop_length) {
  auto rig = std::make_shared<StereoRig>(config.camera);
  VioEstimator estimator(config, rig);
  estimator.initialize(0.0, world.truth(0.0), gtsam::imuBias::ConstantBias());
  StopRun r;
  std::optional<gtsam::Point3> at_stop;
  for (const auto& frame : world.frames()) {
    const auto out = estimator.process(frame, world.imu());
    if (!out.initialized) continue;
    // "Stopped" strictly inside the stop (the ramps are excluded either way).
    const bool stopped = frame.t > stop_start + 0.2 && frame.t < stop_start + stop_length - 0.2;
    const bool moving = frame.t < stop_start - 1.2 || frame.t > stop_start + stop_length + 1.2;
    if (moving && out.standstill) ++r.false_still;
    if (stopped) {
      ++r.stopped_frames;
      r.detected_still += out.standstill;
      r.keyframes_stopped += out.is_keyframe;
      if (!at_stop) at_stop = out.state.position();
      r.drift_while_stopped =
          std::max(r.drift_while_stopped, (out.state.position() - *at_stop).norm());
    }
    r.final_error = (out.state.position() - world.truth(frame.t).position()).norm();
  }
  return r;
}

}  // namespace

TEST(VioEstimator, StandstillHoldsThePoseAndAPasserByCannotDragIt) {
  // A robot stops for 15 s while a box (30 % of the features) moves sideways in front of it,
  // the slow coherent mover that otherwise drags the estimate (theory ch. 07 §3.4). With
  // standstill handling the IMU and the image agree "still": the pose is held, keyframes come
  // once a second with zero-velocity / no-motion factors, and the mover cannot drag it.
  Config config;
  sim::SimOptions opt;
  opt.duration_s = 28.0;
  opt.stops = {{6.0, 15.0}};
  opt.dynamic_fraction = 0.3;
  opt.dynamic_period_s = 8.0;  // slow: 0.6 m amplitude over 8 s
  const sim::SimWorld world(config, opt);
  Config off = config;  // the old behaviour: keyframes on the clock, no standstill handling
  off.estimator.standstill_enable = false;
  off.estimator.keyframe_min_parallax_px = 0.0;
  const StopRun with = runStopAndGo(config, world, 6.0, 15.0);
  const StopRun without = runStopAndGo(off, world, 6.0, 15.0);
  std::printf(
      "[standstill] on:  still detected in %d/%d stopped frames, %d false while moving, "
      "%d keyframes while stopped, drift while stopped %.4f m, final error %.3f m\n",
      with.detected_still, with.stopped_frames, with.false_still, with.keyframes_stopped,
      with.drift_while_stopped, with.final_error);
  std::printf(
      "[standstill] off: %d keyframes while stopped, drift while stopped %.4f m, final "
      "error %.3f m\n",
      without.keyframes_stopped, without.drift_while_stopped, without.final_error);
  EXPECT_EQ(with.false_still, 0) << "never 'still' while moving";
  EXPECT_GT(with.detected_still, with.stopped_frames * 8 / 10);
  EXPECT_LT(with.keyframes_stopped, without.keyframes_stopped / 5);
  // What remains is the window re-estimating the held keyframe, not the mover's pull.
  EXPECT_LT(with.drift_while_stopped, 0.03);
  EXPECT_LT(with.drift_while_stopped, 0.5 * without.drift_while_stopped);
  EXPECT_LT(with.final_error, without.final_error + 0.02);
}

TEST(VioEstimator, IsDeterministic) {
  Config config;
  sim::SimOptions opt;
  opt.duration_s = 5.0;
  const sim::SimWorld world(config, opt);
  const RunResult a = runEstimator(config, world, true);
  const RunResult b = runEstimator(config, world, true);
  EXPECT_TRUE(a.final_pose.equals(b.final_pose, 1e-9));
}

TEST(VioEstimator, GrossOutliersAreReportedAndDoNotHurt) {
  Config config;
  sim::SimOptions clean_opt;
  clean_opt.duration_s = 10.0;
  sim::SimOptions dirty_opt = clean_opt;
  dirty_opt.outlier_fraction = 0.03;  // 3 % of all observations are random mismatches
  const RunResult clean = runEstimator(config, sim::SimWorld(config, clean_opt), true);
  std::unordered_set<int> reported;
  const RunResult dirty = runEstimator(config, sim::SimWorld(config, dirty_opt), true, &reported);
  print("clean", clean);
  print("3% outliers", dirty);
  EXPECT_EQ(dirty.resets, 0);
  EXPECT_GT(dirty.outliers_reported, 0);
  EXPECT_LT(dirty.final_position_error, 2.0 * clean.final_position_error + 0.02);
}

}  // namespace
}  // namespace kestrel
