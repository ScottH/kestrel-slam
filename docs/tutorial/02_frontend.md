# 2. The stereo front-end

**Goal.** Produce stable feature tracks from frame to frame, matched between left and right,
with outliers removed early. Theory: [ch. 04](../theory/04_feature_tracking.md).

## Code tour

`kestrel/frontend/feature_tracker.hpp`, `FeatureTracker::track()`, in order:
1. **Predict** where each feature moves, from the gyro rotation between the frames
   (`R_prev_cur` from preintegration). Fast turns stay trackable.
2. **Track** with pyramidal KLT (OpenCV `calcOpticalFlowPyrLK`), then the **forward-backward
   check**: track back and drop features that do not return to their start.
3. **Geometric check**: RANSAC on the fundamental matrix rejects tracks inconsistent with rigid
   motion.
4. **Stereo match** each feature into the right image (KLT along the epipolar row) and reject
   matches off the row after rectification.
5. **Detect** new corners where the image has room (grid-based), outside masked regions
   (moving objects, chapter 4).

`TrackedFeature` carries a persistent `id` (never reused), raw and rectified pixels, and the
stereo match.

## Run it

```bash
/ws/install/kestrel_core/lib/kestrel_core/run_frontend /data/datasets/ci/tumvi_room1_40s \
  /ws/src/kestrel_slam/kestrel_core/config/tumvi_512.yaml --video /data/results/frontend.mp4
```

It prints features per frame, the stereo match rate, track lengths and timing. The video shows
the tracks; `--no-gyro` turns off gyro prediction.

## What you should see

On TUM-VI room1: about 150 features per frame, a stereo match rate well above 80 %, a median
track length of tens of frames, and a few milliseconds per frame (benchmarks, "Front end on real
images").

## Experiments

1. `--no-gyro` on a sequence with fast turns: how many more tracks are lost per frame?
2. Loosen the forward-backward threshold (`frontend:` section) and watch the VIO ATE with
   `regression_report.py --ci --set frontend.<key>=<value>`. Bad tracks that survive the
   front-end end up as outliers the back-end must catch.
3. Track on a laser-on Gemini frame (interleave mode): the projector's dots move with the camera
   and pull the motion estimate towards zero. That is why the ROS node skips those frames
   ([09_ros.md](09_ros.md)).

## Lessons

* **Reject early.** Every gross mismatch that reaches the estimator costs a robust kernel's
  attention and, worse, can create a landmark. The forward-backward check and F-RANSAC are
  cheap insurance.
* **Masks at detection, not at tracking.** Masking (chapter 4) blocks *new* features in a
  region, but keeps tracking existing ones until the back-end flags them.
