# Turkey in ROS 2 (M9)

`turkey_ros` wraps the SLAM library in a ROS 2 node for Jazzy. It publishes everything Nav2
needs:
* the REP-105 TF chain `map → odom → base_link`;
* odometry at the IMU rate;
* a latched 2D occupancy grid on `/map`;

It also publishes everything you need to watch it work in Foxglove.

The node is a thin adapter. All the SLAM work happens in `turkey_core`, the same library the
offline runner `run_vio` uses. As a result, **replaying a bag through the node gives byte-identical
results to `run_vio`**. CI checks this on every commit (§ 6).

## 1. Running it

Everything runs in Docker (`docker compose build` once).

| What | Command |
|------|---------|
| Camera + SLAM, live | `docker compose run --rm slam` |
| ... with Foxglove | `docker compose run --rm slam foxglove:=true`, then open `ws://<machine>:8765` in [Foxglove](https://app.foxglove.dev) |
| ... laser in interleave mode | `docker compose run --rm slam laser_mode:=interleave` |
| ... camera mounted on a robot | `docker compose run --rm slam mount_x:=0.25 mount_z:=0.9 mount_pitch:=-0.2` (or `publish_mount:=false` if the URDF publishes `base_link → camera_link`) |
| ... relocalize in a saved map | `docker compose run --rm slam load_map:=/data/maps/warehouse.yml.gz` |
| ... localize only (map frozen) | `docker compose run --rm slam load_map:=/data/maps/warehouse.yml.gz localization_only:=true` |
| ... dark IR images | `docker compose run --rm slam ir_brightness:=100` (same exposure options as the capture tool, [capture guide §3](hardware/capture_guide.md)) |
| Replay a bag | `docker compose run --rm slam --bag /data/bags/<name> config_file:=<yaml> foxglove:=true` |
| All arguments | `docker compose run --rm slam --help` (or `--bag x --help`) |

Three launch files sit under `turkey_ros/launch/`:
* `gemini_335lg.launch.py`: starts the Orbbec driver (the capture tool's settings), the camera
  mount TF and Turkey;
* `bag.launch.py`: plays a bag with `--clock` into a deterministic node, which stops when the bag
  ends. The player starts **paused**; the node resumes it (`start_player_service`) once it sees
  it publishing every input topic, so no data is sent before the two have discovered each other
  (the player keeps what it sent for a subscriber that matches a moment late: transient_local).
  If that never happens, or no input arrives after playback starts, the node logs why and exits
  after `start_timeout_s` (30 s) instead of waiting forever (with a fixed 3 s start delay, 3 of 21
  replays of the first Gemini recording received nothing and hung);
* `turkey.launch.py`: the node alone.

**A replay has its own ROS graph.** `slam --bag` runs on a random private ROS domain (50–99)
with discovery limited to this machine, and prints it (`[slam] replaying on ROS domain 66 ...`).
Otherwise anything else publishing the same topics on the same domain, such as a second replay,
the live camera driver or a ROS machine on the LAN, is mixed into the run: frames arrive twice and
out of order, `/clock` jumps back, and the result is meaningless (found on the first Gemini
recording: 833 frames received from 488 stereo pairs). `foxglove:=true` starts the bridge
inside the replay, so Foxglove still connects. To reach the replay from another shell, choose the
domain (`TURKEY_REPLAY_DOMAIN=60 docker compose run ...`, then `ROS_DOMAIN_ID=60` there);
`TURKEY_REPLAY_DOMAIN=shared` keeps `ROS_DOMAIN_ID`. As a second line of defence the node drops
stereo frames and IMU samples whose stamp is not newer than the last one, warns when an input
topic (or `/clock`) has more than one publisher, and counts both (`~/status.stale_frames`,
`input_publishers`; `node_stats.json`: `stale_frames`, `stale_imu`, `max_input_publishers`).

**No camera yet?** `tools/asl_to_bag.py` converts any EuRoC / TUM-VI sequence into a bag that
looks like the Gemini driver's output: the same topics, `camera_info` and static TF.

```bash
docker compose run --rm shell tools/asl_to_bag.py /data/datasets/tumvi/room1_512_16 \
    turkey_core/config/tumvi_512.yaml /data/bags/tumvi_room1
docker compose run --rm slam --bag /data/bags/tumvi_room1 \
    config_file:=/ws/src/turkey_slam/turkey_core/config/tumvi_512.yaml foxglove:=true
```

## 2. Interface

### Subscribed

| Topic | Type | Notes |
|-------|------|-------|
| `/camera/left_ir/image_raw`, `/camera/right_ir/image_raw` | `sensor_msgs/Image` | mono8 (mono16 and colour are converted); synchronized pairs |
| `/camera/gyro_accel/sample` | `sensor_msgs/Imu` | the driver's fused gyro + accelerometer |
| `/camera/{left,right}_ir/camera_info` | `sensor_msgs/CameraInfo` | only with `calibration:=camera_info` |
| `mask` (parameter, off by default) | `sensor_msgs/Image` | mono8, same stamp as the left image; non-zero pixels are ignored (e.g. people from a segmenter) |
| `laser_metadata` (parameter) | `orbbec_camera_msgs/Metadata` | per-frame JSON; frames with `frame_laser_power ≠ 0` are skipped (interleave mode) |
| `/tf`, `/tf_static` | | camera ↔ IMU extrinsics, `base_link → IMU` |

### Published

| Topic | Type | Rate | What |
|-------|------|------|------|
| `/odom` + TF `odom → base_link` | `nav_msgs/Odometry` | IMU rate (200 Hz) | latest keyframe state integrated forward with the IMU; twist in `base_link`; **covariance** (below) |
| TF `map → odom` | | frame rate | drift correction from loop closure; only once localized |
| `/map` | `nav_msgs/OccupancyGrid` | ≤ 0.5 Hz, **latched** | the 2D grid for Nav2 (theory ch. 10 §7) |
| `~/pose` | `geometry_msgs/PoseStamped` | frame rate | `base_link` in `map` |
| `~/path` | `nav_msgs/Path` | ≤ 0.5 Hz | optimized keyframe poses |
| `~/pose_graph` | `visualization_msgs/MarkerArray` | ≤ 0.5 Hz | keyframes (blue) and loop closures (magenta) |
| `~/landmarks` | `sensor_msgs/PointCloud2` | keyframes | landmarks in the VIO window (`odom`) |
| `~/voxels` | `sensor_msgs/PointCloud2` | ≤ 0.5 Hz | occupied voxels, field `height` above the floor |
| `~/map_points` | `sensor_msgs/PointCloud2` | ≤ 0.5 Hz | sparse map, field `persistence` (M7) |
| `~/changes` | `visualization_msgs/MarkerArray` | on change | appeared (green) / disappeared (red) voxels, kept for 2 min |
| `~/status` | `turkey_interfaces/Status` | every frame | health: initialized / localized / reset, tracking, timing (frame, front end, estimator, solve), latency, backlog, map size |

`~` is the node name, `/turkey`. The clouds are computed only while someone subscribes.

### Odometry covariance

`/odom` carries an honest covariance: the VIO window's marginal covariance of the newest
keyframe, propagated to IMU rate. The keyframe covariance is computed off the tracking thread
every `covariance_period_s` (0.5 s, ~20 ms each, theory ch. 06 §6.2) and carried forward with the
preintegration Jacobians: Σ = H₁ Σ_kf H₁ᵀ + H₂ Σ_bias H₂ᵀ + Q_preint. The node then moves it to
`base_link` (adjoint of `base_link ← IMU`) and expresses it in ROS's convention: odom-frame axes,
order `[x y z roll pitch yaw]`. The twist covariance is the velocity marginal in `base_link`,
plus one gyro sample's white noise for the angular rate. Before the first covariance is
available, `pose.covariance[0] = −1` (ROS: unknown).

What to expect: **position and yaw σ grow** with distance (unobservable for VIO); **roll and
pitch stay small** (gravity). On the 40 s CI clip: position σ 0.3 → 2.8 cm, yaw σ 0.3 → 0.65°.
`~/status` shows `position_sigma_m`, `yaw_sigma_deg`, `tilt_sigma_deg` (Foxglove plot
"Uncertainty"). A `robot_localization` EKF fusing `/odom` with wheel odometry needs these
numbers to weigh the two.

### Services

| Service | Request → response | What |
|---------|-------------------|------|
| `~/save_map` | `path` (empty: `map_save_path`) → `success, message, saved_path` | keyframes, pose graph, persistence state, voxel map (refused in localization-only mode) |
| `~/load_map` | `path` → `success, message` | starts a new session in that map; `map → odom` is published again after relocalization |
| `~/reset` | `keep_map` → `success, message` | restarts the odometry; with `keep_map` the current map is kept and the robot relocalizes in it |

Services run in the worker thread between two frames, so they never race the SLAM.

### Localization only

`localization_only:=true` (or `mapping.localization_only: true` in the config) with `load_map`
freezes the loaded map: the robot localizes in it but never changes it. New keyframes still
relocalize and match the map's keyframes (the map's poses held fixed), and loops within the
session still correct the odometry's drift where it leaves the mapped area. There is no voxel
integration, no persistence update and no map-point change, `~/save_map` refuses and
`save_map_on_exit` is ignored. `~/status.localization_only` shows the mode.

On the EuRoC / TUM-VI map → query pairs (`tools/relocalization_report.py --localization-only`)
the pose error is the same as in mapping mode and the loop closer does a third less work
(docs/performance.md §10–13). Use it when the map is good and should stay that way: a session in
poor conditions cannot corrupt it, and the CPU is free for the rest of the robot.

### Frames

```
map ──(Turkey, after relocalization)──▶ odom ──(Turkey, IMU rate)──▶ base_link
                                                                       │ (URDF / camera_mount)
                                                                       ▼
                                                    camera_link ─ … ─ IMU frame ─▶ IR optical frames
                                                                   (driver's static TF)
```

Turkey estimates the pose of the **IMU** (its "body"). At start-up it looks up
`base_link → IMU` once in TF and publishes `odom → base_link`. If that transform is missing it
warns and treats `base_link` as the IMU.

## 3. Parameters

All parameters are listed with `--help`. The important ones:

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `config_file` | `config/gemini_335lg.yaml` | the Turkey configuration (theory chapters explain each block) |
| `calibration` | `yaml` (`camera_info` in the Gemini launch) | intrinsics + extrinsics from the YAML, or from the driver's `camera_info` + TF. After a Kalibr calibration (D1/D2) use the YAML |
| `deterministic` | `false` (`true` in the bag launch) | loop closure inline and no dropped frames: results equal `run_vio` |
| `odom_source` | `imu` (`frame` in the bag launch) | `/odom` at the IMU rate, or once per frame |
| `max_queue_frames` | 10 | live: if processing falls behind, the oldest frames are dropped (counted in `~/status`) |
| `imu_wait_s` | 0 live, 0.02 replay | how far past a frame the IMU must reach before the frame is processed |
| `covariance_period_s` | 0.5 | recompute the odometry covariance this often (0: off, `/odom` reports unknown) |
| `reliable_input` | `true` (`false` live) | reliable subscriptions for bags; best-effort accepts any driver QoS |
| `load_map`, `map_save_path`, `save_map_on_exit` | | multi-session maps (M6) |
| `localization_only` | `false` | with `load_map`: the map is frozen, see below |
| `output_dir` | | on shutdown, write the same files as `run_vio` (trajectories, loops, grid) |
| `start_player_service` | `/rosbag2_player/resume` in the bag launch, else empty | resume this paused bag player once it and every input topic are discovered |
| `transient_local_input` | `true` in the bag launch, else `false` | replays: subscribe transient_local, so messages the player sent just before it matched the node still arrive (`config/replay_qos.yaml`) |
| `start_timeout_s` | 30 | replays: exit with an error if the player is not discovered, or no input arrives, within this long |

## 4. How the node is built (and why)

* **Callbacks only enqueue.** The stereo, IMU, mask and metadata callbacks copy the data into
  queues and return immediately.
* **One worker thread owns the `SlamSystem`.** It processes frames strictly in time order. Before
  each frame it hands over all IMU samples up to that frame, exactly as `run_vio` does. Live,
  replayed and offline, the estimator therefore sees the same inputs. That is why the replay check
  can demand identical bytes.
* **IMU-rate odometry.** Nav2's controllers want a fresh pose at a high rate, not one per frame
  after up to 50 ms of processing. After each frame the worker stores the newest keyframe state and
  bias. The IMU callback preintegrates from there to the current sample, the same prediction the
  VIO uses, and publishes `/odom` and the TF at once. It gives up after 0.5 s without a new
  keyframe rather than extrapolate.
* **Live vs. replay.** Live, loop closure runs in its own thread, so the odometry never waits for
  a pose-graph optimization. Replay (`deterministic`) runs it inline, like `run_vio`.
* **Estimator beside the front end** (`estimator.pipelined`, on in the Gemini config). The
  estimator of one frame runs on its own thread while the worker tracks the next one; its feedback
  to the front end arrives one frame late, always, so replays stay byte-identical to `run_vio`.
  Live, a result is collected as soon as no new frame waits, so results are not held back when
  there is no backlog ([performance.md §5](performance.md#5-the-estimator-beside-the-front-end-pr-30)).
* **Map topics on their own thread.** Every `map_period_s` (on a keyframe) the worker only asks;
  a map thread builds and publishes the path, pose graph, points, voxels and grid. A voxel
  snapshot waits for the voxel lock, which the loop closer holds while it integrates or rebuilds;
  on the worker that stalled tracking by up to 270 ms on a laptop and dropped frames.

### Where the time goes (profiling)

With `output_dir` set, every run writes the time of each stage (wall-clock milliseconds):

* `frame_timing.csv`: one row per processed frame. Front end (`preprocess`, `track`, `detect`,
  `stereo`, total `frontend`), the smoother update (`solve`, keyframes), the estimator's whole
  turn (`estimator`), front end + estimator + inline loop closure (`slam`), publishing
  (`publish`) and `total` = `slam` + `publish`. `queued` shows the backlog.
* `node_stats.json` → `timing_ms.worker_busy_per_frame`: the worker thread's real load per frame.
  At 30 fps live it must stay under 33 ms or frames are dropped. Without `estimator.pipelined`
  it equals the mean `total`; with it, it is smaller, because the estimator runs on its own
  thread beside the next frame's front end.
* `keyframe_timing.csv`: one row per keyframe in the loop closer: ORB description (`describe`),
  pose graph (`graph`), place recognition + verification + optimization (`detect`), dense stereo
  (`disparity`, shared by persistence and the voxel map), `persistence`, voxel integration
  (`voxels`), voxel rebuilds after loop closures (`rebuild`) and map points (`map_points`). Live
  this runs in its own thread; in replays it is part of the frame's `slam` time.
* `node_stats.json` → `timing_ms`: median, p95 and mean of every column, and of the map thread's
  publishes (`map_thread.publish`).

What these numbers showed, every change made since and what each bought (map thread, fewer
keyframes, cheaper detection, the pipelined estimator): [performance.md](performance.md).

## 5. Visualization

Open `tools/foxglove/turkey_ros_layout.json` in Foxglove (**Layouts → Import**). It shows:
* **3D (robot)**: landmarks, keyframe path, pose graph and change markers, following `base_link`;
* **3D (map)**: top-down Nav2 grid, voxels coloured by height, changes, the corrected path;
* the left IR image;
* **state timeline**: initialized, localized, resets, skipped laser frames;
* **plots**: timing (frame, front end, estimator, solve, latency), tracking (features, landmarks, outliers), and map
  (voxels, changes, pruned points, loops);
* the ROS log.

`run_vio --foxglove` keeps its own, more detailed layout (`turkey_layout.json`, with features in
the image and the window factor graph). See [visualization.md](visualization.md).

## 6. Verification: `tools/ros_replay_check.py`

The check converts the dataset to a bag (if needed), runs `run_vio` on the dataset, and replays
the bag through `bag.launch.py`. Alongside the replay, a monitor subscribes to every output and to
TF. The check then:
* **exact mode** (default, in CI): requires byte-identical `estimate.tum`, `estimate_map.tum`,
  `keyframes_map.tum`, `loops.txt`, `grid.pgm` and `grid.yaml`;
* **`--calibration camera_info`**: the calibration recovered from `camera_info` + TF must match
  the YAML to 1e-9. The extrinsics pass through a TF quaternion, which changes the last bits, and
  the VIO amplifies such changes, so here the ATE must match `run_vio` within the CI tolerances
  instead of the bytes;
* **`--mode live`**: as on the robot. It also calls `~/save_map` after 15 s and then `~/load_map`,
  and requires the node to relocalize in the reloaded map;
* **always**:
  * every output topic is published;
  * `map → odom → base_link` exists and every frame has one parent;
  * Nav2's `map_server` loads the node's `grid.yaml`;
  * latency and rates are reported.

Results on the CI clip (TUM-VI room1, 40 s, 20 Hz stereo, 200 Hz IMU, gpubox i7-12700K):

| Mode | Result |
|------|--------|
| exact | all six files **byte-identical** to `run_vio` |
| camera_info | calibration within 6.5e-13 of the YAML; ATE VIO 1.72 vs. 1.68 cm, SLAM 1.42 vs. 1.39 cm |
| live | `/odom` at **199 Hz**; save → load → relocalized after 29 frames (1.5 s) |

| Live timing [ms] | p50 | p95 | max |
|---|---:|---:|---:|
| processing per frame | 13.4 | 45.1 | 74 |
| latency, frame arrival → result | 16.7 | 48.1 | 217 |

**No lost input.** A reliable publisher keeps only `depth` unacknowledged messages. With the
bag player's default (a short history), a node that is starved for ~50 ms on a loaded machine
loses 200 Hz IMU samples: the player overwrites them before they are delivered. That made the
exact check flaky: on a 20-thread machine at load 90, 8 of 7989 IMU samples were lost and the
trajectory diverged by micrometres from the 13th frame on. It happened in CI too, and on `main`.
`bag.launch.py` therefore plays with deep reliable histories (`config/replay_qos.yaml`). The node
reports what it received (`node_stats.json`), and the check fails if anything is missing. With
the deep histories, three exact replays at load 90–121 were all byte-identical.

**No foreign input.** The check runs on its own ROS domain (as `slam --bag`, §1) and fails on
mixed input: stale frames or more than one publisher on an input topic.

Latency is measured from the frame's arrival at the node to its result, so it includes queueing.
In deterministic mode it is higher (p50 64 ms) because loop closure and the voxel map run inline.

## 7. Nav2

* **Map:** `/map` is latched (`transient_local`), like `map_server`'s, so a costmap's static layer
  that starts later still receives it. `grid.pgm` / `grid.yaml` (written with `output_dir`, or by
  `run_vio`) load in `nav2_map_server` (checked above).
* **Localization:** Turkey replaces AMCL. Don't start `amcl` or a second `map → odom`
  publisher.
* **Odometry:** `/odom` can feed the controller directly, or a `robot_localization` EKF together
  with wheel odometry. Fusing wheel odometry inside Turkey is M13.

## 8. Known limits and open items

* **Laser interleave:** filtering by metadata is implemented, with the key taken from the driver
  source (`frame_laser_power`). It still needs a real interleave recording to confirm that zero
  tracks land on the laser dots.
* **`camera_info` calibration** assumes raw (unrectified) IR images with K and D. The Gemini
  driver's factory calibration is a starting point; Kalibr (D1/D2) is better.
* **Field test F2** (Nav2 driving goals on the robot) needs the robot.
