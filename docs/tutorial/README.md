# Kestrel tutorial: theory → code → experiments

The [theory chapters](../theory/README.md) explain *why* each module works the way it does. This
tutorial follows the same modules into the **code** and onto **data**. Each chapter takes about
an hour and has the same parts:

1. **Goal**: what the module is for, and the theory chapter to read first.
2. **Code tour**: the files and the few functions that matter, in reading order.
3. **Run it**: commands that work on a clean machine with only Docker (see
   [00_reproduce.md](00_reproduce.md) for data and setup).
4. **What you should see**: the numbers Kestrel measures, from [benchmarks.md](../benchmarks.md).
5. **Experiments**: change one thing (most often a config value with
   `regression_report.py --set section.key=value`), predict what happens, then check.
6. **Lessons**: what went wrong while building the module, and how it was found. These are the
   most useful part: each is a real failure that a test or a metric caught.

| # | Chapter | Theory | Milestone |
|---|---------|--------|-----------|
| 0 | [Reproduce our results](00_reproduce.md) | — | — |
| 1 | [Sensors: IMU preintegration and the stereo rig](01_sensors.md) | ch. 01–03 | M1 |
| 2 | [The stereo front-end](02_frontend.md) | ch. 04 | M2 |
| 3 | [Sliding-window VIO](03_vio.md) | ch. 05–06 | M3 |
| 4 | [Moving objects](04_dynamic.md) | ch. 07 | M4 |
| 5 | [Loop closure](05_loop_closure.md) | ch. 08 | M5 |
| 6 | [Multi-session maps and relocalization](06_multisession.md) | ch. 08 §7 | M6 |
| 7 | [Lifelong mapping](07_lifelong.md) | ch. 09 | M7 |
| 8 | [The voxel map and change detection](08_voxels.md) | ch. 10 | M8 |
| 9 | [Kestrel in ROS 2](09_ros.md) | — | M9 |
| 10 | [Measuring a SLAM system](10_evaluation.md) | ch. 11 | M10 |

**Conventions.** Commands run inside the dev container. Either open a shell with
`docker compose run --rm shell` and type them, or prefix a single command with
`docker compose run --rm shell`. `/ws/src/kestrel_slam` is the repository and `/data` your
`$KESTREL_DATA_DIR`. Code references are `path:function`, so search for the function name.
