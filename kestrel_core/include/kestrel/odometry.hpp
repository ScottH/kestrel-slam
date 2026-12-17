// SPDX-License-Identifier: Apache-2.0
//
// kestrel/odometry.hpp — the visual-inertial odometry pipeline: IMU buffer → front-end →
// estimator, with the feedback between them.
//
// TUTORIAL NOTE
// -------------
// This class is the "wiring diagram" of the odometry, kept separate from the algorithms so that
// each piece stays testable on its own:
//
//   addImu() ──► IMU buffer ───────────────┬──────────────────────────────┐
//                                          │ gyro rotation between frames │ preintegration
//   addStereo() ──► FeatureTracker ◄───────┘                              ▼
//                       │  FeatureFrame                              VioEstimator
//                       └──────────────────────────────────────────────►  │
//                       ▲            outlier track ids (feedback)          │
//                       ├──────────────────────────────────────────────────┤
//                       │   detection mask ◄── DynamicHeatGrid ◄───────────┘
//                       │                      (where outliers cluster, M4)
//
// A frame goes through three steps: track() (front end), start() (estimator) and collect()
// (the estimator's result, and its feedback to the front end). addStereo() runs them in a row,
// single-threaded: deterministic and easy to debug. With `estimator.pipelined`, start() runs the
// estimator on a worker thread so the caller can track() the next frame meanwhile; the feedback
// of frame n then reaches the front end one frame later (after frame n+1 was tracked), always,
// so a pipelined run is deterministic too (docs/performance.md). The caller must deliver IMU
// samples up to a frame's timestamp before tracking that frame.

#pragma once

#include <condition_variable>
#include <deque>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include "kestrel/config.hpp"
#include "kestrel/estimator/vio_estimator.hpp"
#include "kestrel/frontend/dynamic_heat_grid.hpp"
#include "kestrel/frontend/feature_tracker.hpp"
#include "kestrel/imu/imu.hpp"
#include "kestrel/sensors/stereo_rig.hpp"

namespace kestrel {

/// One frame through the odometry: its inputs, front-end output and estimator output.
struct FrameResult {
  double t = 0.0;       ///< frame time as passed to track() (camera clock)
  cv::Mat left, right;  ///< the raw images (loop closure, visualization)
  FeatureFrame frame;   ///< front-end output (outlier tracks of the previous frame removed)
  VioEstimator::Output odometry;
  double track_ms = 0.0;     ///< front end (wall clock)
  double estimate_ms = 0.0;  ///< estimator (wall clock, on the worker thread when pipelined)
};

class VisualInertialOdometry {
 public:
  explicit VisualInertialOdometry(const Config& config);

  /// Buffers one IMU sample (timestamps must increase).
  void addImu(const ImuSample& sample);

  /// Processes a stereo pair (raw, 8-bit grayscale). Returns nullopt — without consuming the
  /// frame — if the IMU has not yet reached time t; call again after more addImu() calls.
  /// `mask` (optional, CV_8U, raw left image size): non-zero pixels are excluded, e.g. people
  /// from a segmentation network (theory ch. 07 §5).
  std::optional<VioEstimator::Output> addStereo(double t, const cv::Mat& left, const cv::Mat& right,
                                                const cv::Mat& mask = cv::Mat());

  ~VisualInertialOdometry();

  // --- the three steps of addStereo(), for pipelining -----------------------------------------
  /// Front end on a new frame. Returns false — without consuming it — if the IMU has not yet
  /// reached t. Allowed while the estimator runs (pipelined); not while a tracked frame waits
  /// for start().
  bool track(double t, const cv::Mat& left, const cv::Mat& right, const cv::Mat& mask = cv::Mat());
  /// Starts the estimator on the tracked frame: on the worker thread when pipelined, else here.
  /// Requires a tracked frame and no result waiting for collect().
  void start();
  /// The started frame's result (waits for it), after applying its feedback to the front end.
  /// nullopt if nothing was started. Between collect() and the next start() the estimator is
  /// idle: only then may estimator() be read.
  std::optional<FrameResult> collect();
  bool hasTracked() const { return tracked_.has_value(); }
  bool started() const { return job_.has_value(); }
  /// The started frame's estimator has finished (collect() will not wait).
  bool resultReady() const;
  bool pipelined() const { return config_.estimator.pipelined; }

  /// IMU-rate prediction: latest estimate propagated to time t using buffered IMU samples.
  /// Returns nullopt before initialization or if t is outside the buffered IMU data.
  std::optional<gtsam::NavState> predict(double t) const;

  /// The front-end output of the last tracked frame (prefer FrameResult::frame).
  const FeatureFrame& lastFrame() const { return last_frame_; }
  const StereoRig& rig() const { return *rig_; }
  const VioEstimator& estimator() const { return estimator_; }
  /// The dynamic heat grid, or nullptr when dynamic handling is disabled.
  const DynamicHeatGrid* heatGrid() const { return heat_ ? &*heat_ : nullptr; }

 private:
  std::vector<ImuSample> imuSince(double t) const;

  /// A tracked frame and what is needed to track it again (after an estimator reset).
  struct Tracked {
    FrameResult result;
    double t_cam = 0.0;
    cv::Mat mask;
    std::optional<double> prev_t;  ///< last_frame_t_ before this frame
  };
  Tracked trackFrame(double t, double t_cam, const cv::Mat& left, const cv::Mat& right,
                     const cv::Mat& mask, const std::optional<double>& prev_t);
  void runJob();  ///< estimator on job_ (worker thread or caller)
  void workerLoop();

  Config config_;
  std::shared_ptr<StereoRig> rig_;
  FeatureTracker tracker_;
  VioEstimator estimator_;
  std::optional<DynamicHeatGrid> heat_;
  ImuParamsPtr imu_params_;
  std::deque<ImuSample> imu_;
  std::optional<double> last_frame_t_;
  FeatureFrame last_frame_;
  /// Estimator feedback the front end may use while the estimator runs: the gyro bias as of the
  /// last collect() (sequential: the previous frame; pipelined: the one before).
  gtsam::imuBias::ConstantBias bias_for_tracking_;

  std::optional<Tracked> tracked_;  ///< tracked, not yet started
  struct Job {
    Tracked frame;
    std::vector<ImuSample> imu;
    bool done = false;
    std::exception_ptr error;
  };
  std::optional<Job> job_;  ///< started, not yet collected (done/output guarded by job_mutex_)

  // Worker thread (pipelined only).
  std::thread worker_;
  mutable std::mutex job_mutex_;
  std::condition_variable job_cv_;
  bool job_pending_ = false, stop_ = false;
};

}  // namespace kestrel
