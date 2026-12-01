# 1. Sensors: IMU preintegration and the stereo rig

**Goal.** Turn the raw sensors into what the estimator needs:
* relative motion between keyframes from 200 Hz IMU samples (*preintegration*);
* rectified stereo pixels that triangulate to 3-D points.

Theory: [ch. 01](../theory/01_lie_groups.md) (rotations on manifolds),
[ch. 02](../theory/02_cameras_and_stereo.md) (cameras, stereo),
[ch. 03](../theory/03_imu_and_preintegration.md) (IMU, preintegration).

## Code tour

| File | Read |
|------|------|
| `kestrel/imu/imu.hpp` | `ImuSample`; `makeImuParams()` turns the config's noise densities into GTSAM's `PreintegrationCombinedParams`; `integrateImu()` feeds samples between two times into a `PreintegratedCombinedMeasurements`, **interpolating** at both ends (midpoint rule) |
| `kestrel/sensors/stereo_rig.hpp` | `StereoRig`: OpenCV rectification maps from the YAML calibration, `rectifyLeft()` for points, `triangulate()` for a rectified stereo pair, `bodyToRectifiedLeft()` (the extrinsic every factor uses) |
| `kestrel/config.hpp` | `CameraConfig`, `ImuConfig`: every number documented, Kalibr units |

Kestrel does not implement preintegration itself. GTSAM's (Forster et al.) is used as is, and
Kestrel's part is feeding it correctly: timestamps, interpolation, units.

## Run it

```bash
/ws/build/kestrel_core/test_imu          # preintegration vs. a ground-truth trajectory
/ws/build/kestrel_core/test_stereo_rig   # rectification round trip, triangulation accuracy
```

## What you should see

The IMU tests integrate GTSAM's own `Scenario` trajectories, so the truth is exact.
Preintegrated relative poses match to well below a millimetre over 0.1 s. A stereo point at
3 m triangulates back to sub-millimetre accuracy in the noise-free case.

## Experiments

1. In `test_imu`, replace the midpoint interpolation in `integrateImu()` with "hold the last
   sample". On a fast rotation, how large does the error over 0.1 s get? (This is why the
   interpolation exists.)
2. Change `imu.rate_hz` in a config without changing the data. Which check catches it? Hint:
   the noise model is a density, and the per-sample noise is density · √rate.
3. Triangulate a point at 1, 3, 10 m and add 0.5 px of disparity noise. The depth error grows
   with z²: compute σ_z = z² σ_d / (f b) for the Gemini (f ≈ 430 px, b = 95 mm) and compare.

## Lessons

* **Units.** Kalibr gives noise densities (per √Hz); a per-sample σ is the density times
  √rate. Mixing them up makes the estimator either ignore the IMU or trust it blindly.
* **Time.** Every timestamp comes from the dataset as integer nanoseconds and becomes seconds as
  `ns * 1e-9`, exactly once, everywhere. The ROS node matches `run_vio` byte for byte only
  because of this ([09_ros.md](09_ros.md)).
