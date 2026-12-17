// SPDX-License-Identifier: Apache-2.0
//
// The VIO pipeline wiring. See kestrel/odometry.hpp.

#include "kestrel/odometry.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <stdexcept>
#include <unordered_set>

#include "kestrel/common/logging.hpp"

namespace kestrel {

namespace {

double msSince(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

}  // namespace

VisualInertialOdometry::VisualInertialOdometry(const Config& config)
    : config_(config),
      rig_(std::make_shared<StereoRig>(config.camera)),
      tracker_(config.frontend, rig_),
      estimator_(config, rig_),
      imu_params_(makeImuParams(config.imu)) {
  if (config.dynamic.enable)
    heat_.emplace(config.dynamic, config.camera.width, config.camera.height);
  bias_for_tracking_ = estimator_.bias();
  if (config_.estimator.pipelined) worker_ = std::thread([this] { workerLoop(); });
}

VisualInertialOdometry::~VisualInertialOdometry() {
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    stop_ = true;
  }
  job_cv_.notify_all();
  if (worker_.joinable()) worker_.join();
}

void VisualInertialOdometry::addImu(const ImuSample& sample) {
  if (!imu_.empty() && sample.t <= imu_.back().t) {
    KLOG_WARN("IMU sample at " << sample.t << " is not newer than the last one; dropped");
    return;
  }
  imu_.push_back(sample);
}

std::vector<ImuSample> VisualInertialOdometry::imuSince(double t) const {
  // One sample before t is needed so the interval start can be interpolated.
  auto it = std::upper_bound(imu_.begin(), imu_.end(), t,
                             [](double v, const ImuSample& s) { return v < s.t; });
  if (it != imu_.begin()) --it;
  return std::vector<ImuSample>(it, imu_.end());
}

std::optional<VioEstimator::Output> VisualInertialOdometry::addStereo(double t, const cv::Mat& left,
                                                                      const cv::Mat& right,
                                                                      const cv::Mat& mask) {
  if (job_) throw std::logic_error("addStereo: a started frame was not collected");
  if (!track(t, left, right, mask)) return std::nullopt;
  start();
  return collect()->odometry;
}

VisualInertialOdometry::Tracked VisualInertialOdometry::trackFrame(
    double t, double t_cam, const cv::Mat& left, const cv::Mat& right, const cv::Mat& mask,
    const std::optional<double>& prev_t) {
  const auto t0 = std::chrono::steady_clock::now();
  // Gyro-aided tracking: rotation between the previous and this frame, bias-corrected with the
  // estimator's gyro bias as of the last collect().
  std::optional<gtsam::Rot3> R_prev_cur;
  if (prev_t) {
    gtsam::PreintegratedCombinedMeasurements pim(imu_params_, bias_for_tracking_);
    const auto samples = imuSince(*prev_t);
    if (integrateImu(samples, *prev_t, t_cam, &pim) > 0) R_prev_cur = pim.deltaRij();
  }
  // Hot cells of the dynamic heat grid get no new features (existing tracks stay).
  const cv::Mat detection_mask = heat_ ? heat_->detectionMask() : cv::Mat();
  Tracked tracked;
  tracked.result.t = t;
  tracked.result.left = left;
  tracked.result.right = right;
  tracked.result.frame = tracker_.track(t_cam, left, right, R_prev_cur, mask, detection_mask);
  tracked.result.track_ms = msSince(t0);
  tracked.t_cam = t_cam;
  tracked.mask = mask;
  tracked.prev_t = prev_t;
  last_frame_ = tracked.result.frame;
  return tracked;
}

bool VisualInertialOdometry::track(double t, const cv::Mat& left, const cv::Mat& right,
                                   const cv::Mat& mask) {
  if (tracked_) throw std::logic_error("track: the previous frame was not started");
  const double t_cam = t + config_.camera.time_offset_s;    // camera clock → IMU clock
  if (imu_.empty() || imu_.back().t < t_cam) return false;  // wait for the IMU
  tracked_ = trackFrame(t, t_cam, left, right, mask, last_frame_t_);
  last_frame_t_ = t_cam;
  return true;
}

void VisualInertialOdometry::start() {
  if (!tracked_) throw std::logic_error("start: no tracked frame");
  if (job_) throw std::logic_error("start: the previous frame was not collected");
  Job job;
  job.frame = std::move(*tracked_);
  tracked_.reset();
  // The estimator needs IMU from its last keyframe (or the static-init window) up to now.
  const double t_cam = job.frame.t_cam;
  const double from = estimator_.hasKeyframe()
                          ? std::min(estimator_.keyframeTime(), t_cam)
                          : t_cam - config_.estimator.init_static_window_s - 0.05;
  job.imu = imuSince(from);
  if (!config_.estimator.pipelined) {
    job_ = std::move(job);
    runJob();
    return;
  }
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    job_ = std::move(job);
    job_pending_ = true;
  }
  job_cv_.notify_all();
}

void VisualInertialOdometry::runJob() {
  // Only the worker (pipelined) or the caller (sequential) runs this; job_ is not resized
  // meanwhile, so its frame and imu are read without the lock.
  const auto t0 = std::chrono::steady_clock::now();
  VioEstimator::Output output;
  std::exception_ptr error;
  try {
    output = estimator_.process(job_->frame.result.frame, job_->imu);
  } catch (...) {
    error = std::current_exception();  // rethrown by collect(), on the caller's thread
  }
  const double ms = msSince(t0);
  std::lock_guard<std::mutex> lock(job_mutex_);
  job_->frame.result.odometry = std::move(output);
  job_->frame.result.estimate_ms = ms;
  job_->error = error;
  job_->done = true;
  job_cv_.notify_all();
}

void VisualInertialOdometry::workerLoop() {
  for (;;) {
    {
      std::unique_lock<std::mutex> lock(job_mutex_);
      job_cv_.wait(lock, [this] { return stop_ || job_pending_; });
      if (stop_) return;
      job_pending_ = false;
    }
    runJob();
  }
}

bool VisualInertialOdometry::resultReady() const {
  std::lock_guard<std::mutex> lock(job_mutex_);
  return job_ && job_->done;
}

std::optional<FrameResult> VisualInertialOdometry::collect() {
  {
    std::unique_lock<std::mutex> lock(job_mutex_);
    if (!job_) return std::nullopt;
    job_cv_.wait(lock, [this] { return job_->done; });
  }
  Job job = std::move(*job_);
  job_.reset();
  if (job.error) std::rethrow_exception(job.error);
  FrameResult result = std::move(job.frame.result);
  const auto& output = result.odometry;

  // Feedback to the front end. Sequential: before the next frame is tracked. Pipelined: the next
  // frame is already tracked, so outlier tracks are also removed from it here, and an estimator
  // reset re-tracks it from scratch.
  if (!output.outlier_ids.empty()) {
    tracker_.dropTracks(output.outlier_ids);
    if (tracked_) {
      const std::unordered_set<int> drop(output.outlier_ids.begin(), output.outlier_ids.end());
      auto& features = tracked_->result.frame.features;
      features.erase(std::remove_if(features.begin(), features.end(),
                                    [&drop](const TrackedFeature& f) { return drop.count(f.id); }),
                     features.end());
    }
  }
  if (heat_ && output.is_keyframe) {
    heat_->update(result.frame.features,
                  std::unordered_set<int>(output.outlier_ids.begin(), output.outlier_ids.end()));
  }
  if (output.reset) {
    tracker_.reset();
    if (heat_) heat_->reset();
    if (tracked_) {
      const Tracked old = std::move(*tracked_);
      tracked_ = trackFrame(old.result.t, old.t_cam, old.result.left, old.result.right, old.mask,
                            old.prev_t);
    }
  }
  bias_for_tracking_ = estimator_.bias();

  // Keep the buffer bounded: nothing older than the last keyframe (minus a margin) is needed.
  const double t_cam = job.frame.t_cam;
  const double keep_from =
      (estimator_.hasKeyframe() ? std::min(estimator_.keyframeTime(), t_cam) : t_cam) -
      std::max(1.0, config_.estimator.init_static_window_s + 0.5);
  while (imu_.size() > 2 && imu_[1].t < keep_from) imu_.pop_front();
  return result;
}

std::optional<gtsam::NavState> VisualInertialOdometry::predict(double t) const {
  if (!estimator_.hasKeyframe() || imu_.empty()) return std::nullopt;
  const double t0 = estimator_.keyframeTime();
  if (t < t0 || t > imu_.back().t) return std::nullopt;
  gtsam::PreintegratedCombinedMeasurements pim(imu_params_, estimator_.bias());
  if (t > t0 && integrateImu(imuSince(t0), t0, t, &pim) <= 0) return std::nullopt;
  return pim.predict(estimator_.keyframeState(), estimator_.bias());
}

}  // namespace kestrel
