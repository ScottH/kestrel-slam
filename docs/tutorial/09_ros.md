# 9. Kestrel in ROS 2

**Goal.** Run the same SLAM code as a ROS 2 node for Nav2, and prove that it really *is* the same
code: a bag replay must give byte-identical results to the offline runner. Reference:
[ros.md](../ros.md).

## Code tour

| Piece | Where |
|-------|-------|
| The node: callbacks only enqueue; **one worker thread** owns the `SlamSystem` and feeds it exactly as `run_vio` does | `kestrel_ros/src/kestrel_node.cpp` (`workerLoop`, `process`) |
| IMU-rate odometry: each IMU sample preintegrated from the latest keyframe, with propagated covariance; while standing still, the held pose | `publishImuRateOdometry()` |
| The covariance thread | `covarianceLoop()`, `kestrel/estimator/keyframe_covariance.hpp` |
| ROS ↔ Kestrel conversions (unit tested) | `kestrel_ros/src/conversions.cpp` |
| Launch: camera + SLAM, bag replay | `kestrel_ros/launch/gemini_335lg.launch.py`, `bag.launch.py` |
| Datasets as Gemini-layout bags | `tools/asl_to_bag.py` |

## Run it

```bash
tools/asl_to_bag.py /data/datasets/ci/tumvi_room1_40s kestrel_core/config/tumvi_512.yaml /data/bags/ci
docker compose run --rm slam --bag /data/bags/ci \
  config_file:=/ws/src/kestrel_slam/kestrel_core/config/tumvi_512.yaml foxglove:=true
tools/ros_replay_check.py                    # node vs. run_vio, TF, topics, Nav2 map_server
tools/ros_replay_check.py --mode live        # as on the robot, with save → load → relocalize
```

Import `tools/foxglove/kestrel_ros_layout.json` in Foxglove to see the topics.

## What you should see

* Exact mode: six result files **identical** to `run_vio`.
* Live mode: `/odom` at about 200 Hz, frame latency about 17 ms median; after `~/load_map` the
  node relocalizes within about 30 frames.
* `/odom` covariance: position σ grows a few cm over 40 s, yaw σ well under 1°.

## Experiments

1. Remove `--qos-profile-overrides-path` from `bag.launch.py`, load the machine
   (`stress`, or a few `run_vio`), and run the exact check. It fails: why? (Read the comment in
   `kestrel_ros/config/replay_qos.yaml`.)
2. `calibration:=camera_info` instead of the YAML: the results are no longer byte-identical but
   equally accurate. Which TF round trip changes the last bits?

## Lessons

* **Make "identical" a test.** Byte-identical replay found a lost-IMU problem (a reliable
  publisher with a short history overwrote samples under load) that a tolerance-based check
  would have hidden.
* **One owner thread.** Every service call (save, load, reset) runs in the worker between
  frames, never racing the SLAM.
