# 3. Sliding-window VIO

**Goal.** Estimate pose, velocity and IMU biases at every keyframe by solving a small
optimization problem over the last ~2 s, without the problem growing over time.
Theory: [ch. 05](../theory/05_nonlinear_least_squares.md) (least squares, robust costs),
[ch. 06](../theory/06_sliding_window_vio.md) (the window, marginalization, observability).

## Code tour

`kestrel/estimator/vio_estimator.hpp`, `VioEstimator`, built on GTSAM's
`IncrementalFixedLagSmoother` (iSAM2 with a time window):

| Function | Does |
|----------|------|
| `initializeStatic()` | roll/pitch from gravity, gyro bias from a still start (and refuses if the body moves) |
| `process()` | predicts with the IMU; decides keyframe / standstill; returns the state every frame |
| `addKeyframe()` | `CombinedImuFactor` to the previous keyframe, visual factors, solve |
| `addVisualFactors()` | stereo factors (Huber) for seen landmarks; **new landmarks only after a second keyframe confirms them**; a weak prior *relative to the first keyframe* |
| `collectOutliers()` | after the solve, observations far off are reported to the front-end and their factors removed |
| `covarianceInput()` | a snapshot for computing the keyframe covariance on another thread (`keyframe_covariance.hpp`) |

`kestrel/odometry.hpp` (`VisualInertialOdometry`) wires the front-end and the estimator together.

## Run it

```bash
R=/ws/install/kestrel_core/lib/kestrel_core/run_vio
$R /data/datasets/tumvi/room1_512_16 /ws/src/kestrel_slam/kestrel_core/config/tumvi_512.yaml /data/results/r1
/opt/evo/bin/python /ws/src/kestrel_slam/tools/evaluate.py /data/results/r1   # ATE / RPE
/opt/evo/bin/python /ws/src/kestrel_slam/tools/metrics.py /data/results/r1    # drift, 4-DoF ATE, latency, memory
```

## What you should see

TUM-VI room1, VIO only: ATE about 10 cm over 146 m (under 0.1 %), RPE about 2 cm per metre, no
resets, a median keyframe solve of about 20 ms. The 4-DoF ATE (aligned by yaw and translation
only) is about the same as the SE(3) one, because VIO knows roll and pitch.

## Experiments

1. `--set estimator.smoother_lag_s=1.0` (and 4.0): a longer window costs time; does it buy
   accuracy?
2. `--set estimator.keyframe_min_parallax_px=0` turns off information-based keyframes. Watch
   the "ms/frame" column (−31 % with them on) and the ATE.
3. `--set estimator.landmark_prior_relative=false` brings back world-frame landmark priors.
   Then run `test_vio_estimator --gtest_filter=*Covariance*`: yaw σ falls below its own prior.
   That is fake information, theory ch. 06 §6.1.
4. Synthetic stop-and-go: `test_vio_estimator --gtest_filter=*Standstill*` prints drift while
   stopped, with and without standstill handling (theory ch. 06 §8.1).

## Lessons

* **Confirm before you trust.** A landmark from a single stereo observation always looks
  self-consistent; one gross mismatch then fights every correct observation. Requiring a second
  keyframe's confirmation removed that failure.
* **"Weak" priors add up.** A 5 m world-frame prior on every landmark held the window's absolute
  yaw: the covariance became overconfident. The covariance test caught it; the fix is a prior
  relative to a pose.
* **Single runs are chaotic.** Identical code from frame 0 and frame 4 can differ by 50 % in
  ATE. Every decision in this repository was made on averages over start frames
  ([10_evaluation.md](10_evaluation.md)).
* **Standstill needs two sensors and hysteresis.** A detector that flickered with pixel noise
  made the estimate *worse* than none: a passer-by dragged it 1.2 m.
