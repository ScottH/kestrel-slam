# Performance: where the time goes, and what was done about it (M10)

Turkey must keep up with the camera. At 30 frames per second a frame's turn on the worker thread
has to average under 33 ms; otherwise frames queue up and live runs drop them. This page records
how the time was measured, every change made to save it, what each change bought, what it cost in
accuracy, and the ideas that did not work. Newest work is at the end of the history.

Machines used throughout:

| | CPU | role |
|---|---|---|
| laptop | Ryzen 7 3700U: 4 cores / 8 threads, 4 MB L3 | the slowest machine Turkey runs on today; stands in for a Jetson |
| gpubox | i7-12700K: 20 threads, RTX 3060 | regression sweeps (8 runs in parallel) |

## How a change is judged

1. **Profile first.** Every run of the ROS node with `output_dir` writes the time of each stage
   (`frame_timing.csv`, `keyframe_timing.csv`, `node_stats.json` → `timing_ms`; see
   [ros.md §4](ros.md#where-the-time-goes-profiling)). `run_vio` writes `frame_ms_*`, `solve_ms_*`
   and the run's wall time `wall_s` to `run_stats.json`. The test case is the office2 recording
   (Gemini 335Lg, 69 s, 2063 frames): replayed (`deterministic`, every frame processed) and live
   (`deterministic:=false`, the bag at real time, frames dropped when the worker falls behind).
2. **Accuracy guard.** `tools/regression_report.py --starts 0 4 8` runs EuRoC and TUM-VI
   (12 sequences, 3 start frames each), compared with a run of the old code from the same starts.
   One run of one sequence is chaotic (odometry ATE moves by ±50 % between start frames), so the
   averages decide. Tolerances: ATE +15 % or +5 mm, no new wrong loops.
3. **Determinism.** A replay gives byte-identical results to `run_vio` (`tools/ros_replay_check.py`,
   in CI). A speed-up may change *when* things run, never the result of a given configuration.
4. **Where it goes.** A change that helps on the camera but fails the guard on the datasets goes
   into the camera's configuration only (`turkey_ros/config/gemini_335lg.yaml`). The dataset
   configurations, and the baselines measured with them, stay as they are.

## History

Laptop, office2 live unless noted. "Worker" is a frame's whole turn on the worker thread (mean).

| # | PR | change | applies to | effect | accuracy |
|---|---|---|---|---|---|
| 0 | #27 | per-stage timing | node | measured: **30.7 % of frames dropped**, worker 44.5 ms | — |
| 1 | #28 | map topics on their own thread | node | dropped 30.7 → 9.1 %, worker 44.5 → 32.1 ms | unchanged |
| 2 | #28 | `keyframe_interval_s: 0.2` (default 0.1) | Gemini config | dropped 9.1 → 2.5 %, worker 32.1 → 23.4 ms | office loops better; datasets 5 / 12 beyond tolerance |
| 3 | #29 | Shi–Tomasi response in cache-sized strips | all | detection 10.7 → 8.2 ms | the same to float rounding |
| 4 | #29 | detection on half resolution | Gemini config | detection 8.2 → 2.6 ms, worker → 17.5 ms; no frame dropped after start-up | office loops better; datasets 3 / 12 beyond tolerance, mean better |
| 5 | #30 | estimator on its own thread, beside the front end | Gemini config (`estimator.pipelined`) | worker 16.9 → 14.5 ms; replays 2–12 % faster; pays off most when frames queue up (slower boards) | mean ATE VIO −6 %, SLAM unchanged; datasets 2 / 12 beyond tolerance |
| 6 | #31 | compiler flags: `-O2`, LTO, `-march=x86-64-v3` / `native`, GTSAM from source | not adopted | gtsam + Turkey at `x86-64-v3`: smoother −10 %, wall time −1 % (gpubox); the rest: none | unchanged; Turkey alone with `-march` crashes |
| 7 | #33 | map keyframes and voxel scans by motion, not time | Gemini config (`loop_closure.map_keyframe_*`, `mapping.voxel_min_*`) | datasets: map keyframes −49 %, wall time −33 %; voxel scans −38 %; office loop: map keyframes −13 %, voxel scans −32 %, voxel time 227 → 105 s | final ATE +7 %, 1 / 12 beyond tolerance; voxel precision ±0, completeness −1.2 pt |
| 8 | #34 | incremental occupied-voxel index: the map thread's snapshot no longer walks the octree under the voxel lock | all | office loop: map publish 1.46 → 0.62 s (median), loop-closer work 448 → 359 s (rebuild-stage lock waits 196 → 102 s) | identical voxels, grid and floor (unit tests) |
| 9 | #34 | local loop search once in the map: radius 5 m + view angle, a global query every 10th | Gemini config (`loop_closure.local_search_*`) | datasets: wall time −14 %; office loop: place recognition 84 → 18 s, loop-closer work 359 → 297 s, run 444 → 392 s | datasets: ATE identical, 0 / 12 beyond tolerance; office: 31 loops, end − start 0.021 m |
| 10 | #36 | voxel map on its own thread (integration, its disparity, rebuild slices while idle) | live (threaded loop closer) | big office loop live-paced: loop-closure thread 297 → 111 s of work; run incl. catch-up 392 → 343 s | unchanged (replays keep one thread, byte-identical) |
| 11 | #36 | a running voxel rebuild restarts when newer loop corrections make it stale | all | office: no second full rebuild after the walk; run 343 → 337 s | identical voxels (unit tests) |
| 12 | #36 | prune every 50 scans, no inner-node refresh while mapping, tree size cached | all | office: integration 169 → 91 s (maintenance 38 → 12 s), map publish 821 → 104 ms; run 337 → 316 s; deterministic replay 429 → 392 s | identical map (inner nodes refreshed before saving) |
| 13 | #36 | localization-only mode (`mapping.localization_only`) | option | EuRoC / TUM-VI query sessions: loop closer −34 %, wall time −23 % | pose error as in mapping mode on all 13 pairs |

### 0. The first profile (PR #27)

office2, replayed (`deterministic`) and live:

| | laptop | gpubox |
|---|---|---|
| replay, wall time / bag time | ≈ 1.9 (mean 63 ms / frame) | ≈ 0.8 (mean 26 ms / frame) |
| live, frames processed | 1430 / 2063 (31 % dropped) | 1978 / 2063 (4 % dropped) |
| live, worker mean / p95 per frame | 44.5 / 81 ms | 18.1 / 39 ms |
| front end per frame (mean) | 22.6 ms (detection 11.1) | 9.6 ms (detection 5.8) |
| smoother per keyframe (mean) | 37.8 ms | 16.9 ms |
| map publish (every 2 s), p95 | 270 ms | 14 ms |
| loop closer per keyframe (mean) | 156 ms (ORB description 40, voxels 64) | 58 ms (description 14, voxels 20) |

What it showed:

* Keyframes came every ~0.14 s (7 per second), so the smoother and the loop closer ran 7 times a
  second.
* The front end alone used 2/3 of the laptop's frame budget.
* `publishMap` ran on the worker thread and waited for `voxel_mutex_`. The loop-closure thread holds
  that lock while it integrates or rebuilds voxels. Those waits are the 270 ms spikes that made the
  laptop drop frames.

### 1–2. Map thread, fewer keyframes (PR #28)

| | frames dropped | worker mean / p95 | end-point error (map) | loops |
|---|---|---|---|---|
| before | 30.7 % | 44.5 / 81 ms | 0.32 m | 2 |
| map topics on their own thread | 9.1 % | 32.1 / 75 ms | 0.30 m | 2 |
| + `keyframe_interval_s: 0.2` (Gemini config) | 2.5 % | 23.4 / 47 ms | 0.11 m | 2 |
| (0.25 instead: loop closure missed the loop) | 2.6 % | 23.0 / 42 ms | 0.42 m | 0 |

On the 122 s office loop (replay), 0.2 gives 0.126 m end-point error, against 0.137 m with 0.1.
The regression suite does not support 0.2 as a global default:

* Mean ATE barely moves: VIO 0.090 → 0.091 m, SLAM final 0.030 → 0.033 m.
* Median time per frame halves (15 → 8 ms).
* But 5 of 12 sequences exceed the tolerances: the fast EuRoC MH_04 and MH_05, and TUM-VI room5,
  which gains 3 wrong loops.

So only the Gemini configuration uses it.

### 3–4. Feature detection (PR #29)

| | detection | front end | worker |
|---|---|---|---|
| `cv::goodFeaturesToTrack` | 10.7 ms | 21.0 ms | 25.1 ms |
| response in cache-sized strips (`turkey::detectCorners`) | 8.2 ms | 18.2 ms | 22.2 ms |
| + `frontend.detect_half_resolution` (Gemini config) | 2.6 ms | 13.0 ms | 17.5 ms |

**Strips.** At 848×480, `cv::cornerMinEigenVal` (most of `goodFeaturesToTrack`) keeps ~5 MB of
float images. That is more than the laptop's L3 cache: 11 ms, against 5.3 ms at 832×480. Strips of
64 rows give the same response to float rounding. On the benchmarks, 34 of 36 runs were
byte-identical and all metrics unchanged.

**Half resolution.** The response is computed on pyramid level 1 and the corners are refined at
full resolution.

* Mean ATE: VIO 0.090 → 0.087 m, SLAM final 0.030 → 0.030 m. Loops and wrong loops unchanged.
* VIO ATE exceeds the tolerance on 3 of 12 sequences and improves by 20–30 % on others. That is
  the usual run-to-run spread of single-sequence odometry.
* On the office recordings (replay), the loop-corrected end-point error goes 0.126 → 0.098 m
  (office_loop) and 0.114 → 0.094 m (office2).

The dataset configurations keep full resolution.

### 5. The estimator beside the front end (PR #30)

After #4 the laptop keeps up live with office2: the 2.5 % "dropped" frames all arrive before the
SLAM system is built, at start-up. The remaining per-frame work is serial: front end (~12 ms),
then the estimator (~5 ms on ordinary frames, ~40 ms on keyframes). `estimator.pipelined` runs the
estimator of frame *n* on its own thread while the front end tracks frame *n+1*:

```
sequential   [track n][estimate n][track n+1][estimate n+1] ...
pipelined    [track n][track n+1 ][track n+2 ] ...
                      [estimate n][estimate n+1] ...
```

`VisualInertialOdometry` splits `addStereo()` into `track()`, `start()` and `collect()`.
`addStereo()` is the three in a row, unchanged. `run_vio` and the node use the steps:

1. `track(n)`
2. `collect()` the result of *n−1*
3. `start(n)`

**The price: feedback one frame late.** The estimator tells the front end three things. Each now
arrives one frame later:

* the gyro bias, used for gyro-aided tracking;
* the outlier tracks to drop;
* the dynamic heat grid, which blocks new features in hot cells.

Outlier tracks are also removed from the already-tracked frame *n+1* before its estimator starts.
After an estimator reset, frame *n+1* is tracked again from scratch. The delay is always exactly
one frame, whatever the thread timing, so a pipelined run is deterministic too. The replay check
runs in CI with both settings, and `test_odometry` checks it on synthetic images.

**Accuracy** (regression suite, 3 starts, vs. the sequential code):

| mean over 12 sequences | sequential | pipelined |
|---|---|---|
| ATE VIO | 0.0901 m | 0.0844 m |
| ATE SLAM online | 0.0454 m | 0.0483 m |
| ATE SLAM final | 0.0301 m | 0.0302 m |
| loops / wrong loops | 971 / 4 | 975 / 3 |

VIO ATE improves on 8 sequences, by up to 31 % (EuRoC MH_02, V1_02). It worsens beyond the
tolerance on the two fast EuRoC sequences: MH_04 0.101 → 0.117 m, MH_05 0.116 → 0.136 m. MH_05's
final SLAM ATE still improves. By the rule above the option stays off in the dataset
configurations.

**Speed.** The overlap saves at most the shorter of the two stages on each frame:

| laptop | sequential | pipelined |
|---|---|---|
| `run_vio` EuRoC MH_01, wall time (182 s of data) | 408 s | 387 s |
| office2 replay through the node, wall time (69 s bag) | 94 s | 83 s |
| office_loop replay, wall time (122 s bag) | 168 s | 165 s |
| office2 live, worker busy per frame | 16.9 ms | 14.5 ms |
| office2 live, frames processed | 2011 / 2063 | 2011 / 2063 |

The 52 frames missing live all arrive before the SLAM system is built, at start-up.

On the camera, office_loop (replay) keeps its 8 loops and ends 0.084 m from the start (0.098 m
sequential). office2's only two loop closures come in the recording's last second, and they are
hit or miss. The sequential replay found them (0.094 m) and the pipelined replay did not
(0.232 m); live it was the other way round.

Offline and in replays, loop closure runs inline on keyframes (~300 ms on the laptop, mostly ORB
description and voxel integration). The estimator thread idles meanwhile, which caps the gain at
about 5 %. Live, loop closure has its own thread. There the node collects a result as soon as no
new frame is waiting, so with no backlog nothing waits one frame. The overlap starts when frames
queue up.

**When it pays off.** A queue simulation with the laptop's measured office2 stage times (frames
every 33.3 ms, queue of 10, stage times scaled to mimic slower CPUs):

| CPU speed vs. laptop | sequential: dropped, latency p50 | pipelined: dropped, latency p50 |
|---|---|---|
| 1× (laptop) | 0, 13 ms | 0, 13 ms |
| ½ | 79, 266 ms | 0, 28 ms |
| 1/2.5 | 386, — | 0, 57 ms |
| ⅓ | 629, — | 212, — |

On the laptop it only adds headroom today (busy 14.5 instead of 16.9 ms of every 33 ms). A
machine 2–2.5× slower, such as a Jetson-class board, keeps up only with it. The Gemini
configuration turns it on; the dataset configurations keep it off (their baselines and the rule
above).

### 6. Compiler flags (PR #31)

Turkey builds with CMake's Release flags (`-O3`, generic x86-64). OpenCV already picks AVX2 code
at run time. GTSAM comes from ROS apt, built for generic x86-64. `tools/compiler_variants.sh`
builds `run_vio` variants into `/data/variants`. Each was timed alone on gpubox (EuRoC MH_01, two
runs each, interleaved) and run through the regression suite (3 starts):

| variant | wall time | smoother median / p95 | accuracy (mean VIO / SLAM final, 3 starts) |
|---|---|---|---|
| stock (apt GTSAM, Turkey `-O3`) | 205 s | 16.5 / 22.0 ms | 0.0901 / 0.0301 m |
| Turkey `-O3` rebuilt (control) | 205 s | 16.4 / 21.8 ms | byte-identical to stock |
| Turkey `-O2` | 205 s | 16.4 / 21.8 ms | 0.0901 / 0.0301 m |
| Turkey LTO | 204 s | 16.4 / 21.9 ms | 0.0901 / 0.0301 m |
| Turkey `-march=x86-64-v3` or `native`, apt GTSAM | — | — | crashes (below) |
| GTSAM 4.2 from source, default flags | 205 s | 16.6 / 22.2 ms | 0.0901 / 0.0300 m |
| GTSAM + Turkey, both `-march=x86-64-v3` | 203 s | 14.9 / 19.2 ms | 0.0901 / 0.0300 m |

Every variant was deterministic and none moved a sequence beyond the tolerances.

* **Optimization level and LTO change nothing.** The time is spent in OpenCV and GTSAM, not in
  Turkey's own code.
* **AVX2 only helps where the math is**, in GTSAM: the smoother is 10 % faster, but that is ~1 %
  of a run. Building GTSAM in the image would cost build time and upkeep for under 1 ms per
  frame, so it is not adopted. Worth revisiting on the Jetson (aarch64), where GTSAM may need a
  source build anyway.
* **Never build Turkey alone with `-march` against the apt GTSAM.** It crashed with heap
  corruption in `gtsam::NoiseModelFactor::linearize`, during the first smoother update. That held
  even with Eigen's alignment capped at 16 bytes (`EIGEN_MAX_ALIGN_BYTES=16`), which was supposed
  to keep the two sides' memory layout compatible. Eigen code compiled for different instruction
  sets must not share objects across a library boundary. Either both or neither.

### 7. Map keyframes and voxel scans by motion (PR #33)

The estimator takes keyframes on a clock (0.2 s in the Gemini config). That suits it: IMU
preintegration error and bias uncertainty grow with time, and the fixed-lag window is a time
span. Until now every one of them also went to the loop closer, whose work per keyframe
(description, place recognition, disparity, persistence, voxels, rebuilds) was 545 ms on the
laptop in the big office loop: it fell 9 minutes behind a 280 s walk. What a map keyframe adds is
a new view, which depends on how far the camera moved or turned, not on time.

* **Map keyframes** (`loop_closure.map_keyframe_min_distance_m / _angle_deg / _max_interval_s`):
  an estimator keyframe goes to the map only if it is that far from the last map keyframe, or
  2 s have passed, or stereo tracking is weak, or the estimator reset, or a loaded map is not yet
  relocalized. The odometry is untouched (same keyframes, same poses: unit test).
* **Odometry edges scaled with their span.** The first try kept each pose-graph odometry edge at
  its fixed sigma (1 mrad, 2 mm). An edge spanning n estimator keyframes then claimed n times the
  confidence that chaining them would have, the graph got stiff, and loop closures corrected
  less: final ATE +17 %. Sigmas now grow by √n.
* **Voxel scans** (`mapping.voxel_min_distance_m / _angle_deg / _max_interval_s`): besides the
  0.5 s cap, integrate only after that much motion, and at least every 2 s so a still camera keeps
  watching for changes.

EuRoC + TUM-VI, 12 sequences × 3 starts on gpubox (sums / means):

| setting | map keyframes | wall time | final ATE | online ATE | loops | wrong | beyond tolerance |
|---|---|---|---|---|---|---|---|
| every one (before) | 15323 | 1900 s | 0.0301 m | 0.0454 m | 971 | 4 | — |
| 0.3 m / 15°, fixed sigmas | 5232 | 1115 s | 0.0351 m | 0.0494 m | 334 | 2 | 5 |
| 0.3 m / 15°, √n sigmas | 5232 | 1131 s | 0.0339 m | 0.0485 m | 340 | 4 | 2 |
| **0.15 m / 10°, √n sigmas** | **7872** | **1267 s** | **0.0321 m** | **0.0469 m** | 521 | 4 | **1** |

VIO ATE is identical in every row (0.0901 m). Fewer loop closures are expected: one per map
keyframe that sees a known place.

Voxel scans, `tools/voxel_report.py` (EuRoC V1_02 against its laser scan; false changes in two
unchanged-scene pairs):

| voxel scans | scans | precision ≤ 10 cm | completeness ≤ 10 cm | false change regions |
|---|---|---|---|---|
| every 0.5 s (before) | 169 | 92.7 % | 38.0 % | 0 / 0 |
| 0.25 m / 10° | 150 | 93.0 % | 38.1 % | 0 / 0 |
| 0.5 m / 15° | 132 | 93.0 % | 37.8 % | 0 / 0 |
| **1.0 m / 20°** | **105** | **93.5 %** | **36.8 %** | 0 / 0 |

Scans 1 m apart still overlap heavily at the 5 m integration range. Raw change events fell too
(17 / 7 → 10 / 0): fewer re-observations from the same spot, fewer flickers.

Big office loop (laptop, live-paced replay, 280 s, 304 m):

| map keyframes / voxel scans | map keyframes | voxel scans | loops | end − start (loop-corrected) | loop-closer work | of it voxels | run incl. catch-up |
|---|---|---|---|---|---|---|---|
| every one / every 0.5 s (before) | 1505 | 452 | 30 | 0.111 m | 794 s | 227 s | 888 s |
| 0.15 m / 10°, voxels 0.25 m / 10° | 1299 | 433 | 29 | 0.052 m | 711 s | 220 s | 804 s |
| 0.15 m / 10°, voxels 0.5 m / 15° | 1303 | 431 | 32 | 0.054 m | 488 s | 156 s | 566 s |
| **0.15 m / 10°, voxels 1 m / 20°** | **1301** | **309** | 26 | 0.141 m | **448 s** | **105 s** | **524 s** |

Live-paced replays are not deterministic (thread timing decides which frames are dropped and
when loops close), so end − start varies by a few cm between runs; there is no ground truth here.

Walking at 1.1 m/s, estimator keyframes are 0.22 m apart, so most pass the 0.15 m test; the
savings are larger when the camera moves slowly, stops or turns on the spot. Voxel scans at the
0.5 s cap are already 0.55 m apart: only the 1 m spacing removes scans at walking speed. **Timing
on the laptop is noisy**: two replays with the same number of keyframes and scans differed by
30 % in loop-closer work (place recognition 175 vs 93 s), from background load. Compare counts,
and the gpubox numbers, rather than single office timings.

Adopted in the Gemini config: map keyframes 0.15 m / 10°, voxel scans 1 m / 20°, both at most 2 s
apart. The EuRoC / TUM-VI configs keep every keyframe (the benchmark baseline).

### 8–9. The loop closer's lock and its search space (PR #34)

A fresh live mapping run (1732 map keyframes, 246 m) left the loop closer at 921 ms per keyframe,
677 s of it in the "rebuild" stage although only one rebuild ran. The stage was **waiting**: the
map thread's snapshot (`LoopCloser::voxelSnapshot`) held the voxel lock while it walked the
whole octree three times (occupied voxels, the 2-D grid, the floor estimate), seconds on a big
map, and the loop closer's voxel update and rebuild steps queue behind that lock.

* **Incremental index** (`VoxelMap`, #8): every integration already knows which voxels changed
  class, so the map keeps the set of occupied voxels, a per-layer histogram for the floor
  estimate and the grid's columns up to date as it goes. A snapshot copies the set; the grid
  recomputes only columns touched since the last one. The index is rebuilt in one walk after a
  map rebuild or load. Outputs are unchanged (unit tests compare against the full walk).
* **Local loop search** (`loop_closure.local_search_radius_m`, #9): once the map is localized,
  place recognition only accepts candidates within 5 m of the current pose whose camera axis is
  within 90° of the current one; every 10th query (and every relocalization query) is still
  global, so drift larger than the radius is still caught.

EuRoC + TUM-VI, 12 sequences × 3 starts on gpubox (every map keyframe, as in the benchmark configs):

| local search | wall time | final ATE | online ATE | loops | wrong | beyond tolerance |
|---|---|---|---|---|---|---|
| off (before) | 1900 s | 0.0301 m | 0.0454 m | 971 | 4 | — |
| **5 m** | **1632 s** | 0.0301 m | 0.0454 m | 973 | 4 | 0 |
| 3 m | 1579 s | 0.0301 m | 0.0454 m | 974 | 4 | 0 |

The datasets are single rooms, so a 5 m radius excludes little; the saving is larger in a big map.

Big office loop (laptop, live-paced replay, Gemini config with #7):

| | loops | end − start | loop-closer work | rebuild stage | voxels | place recognition | map publish median / p95 | run incl. catch-up |
|---|---|---|---|---|---|---|---|---|
| before (#7) | 26 | 0.141 m | 448 s | 196 s | 105 s | 82 s | 1460 / 2382 ms | 524 s |
| + index (#8) | 32 | 0.049 m | 359 s | 102 s | 99 s | 84 s | 623 / 1564 ms | 444 s |
| **+ local search 5 m (#9)** | 31 | 0.021 m | **297 s** | 110 s | 95 s | **18 s** | 610 / 1425 ms | **392 s** |

Adopted: the index everywhere; local search at 5 m in the Gemini config (the dataset configs keep
the global search, the benchmark baseline). Still left in the rebuild stage: the rebuilds
themselves, and waits on the remaining map-thread copies.

### 10–13. Building the map in real time; localization only (PR #36)

How long does it take to turn the biggest capture (big office loop, 279 s, 304 m, 8374 frames)
into a finished map, on the laptop (Ryzen 7 3700U, 4 cores / 8 threads)? Two ways to replay it:

* **deterministic** (every frame, loop closure inline, results identical to `run_vio`): the true
  cost of all the work, one thing after another;
* **live-paced** (`deterministic:=false`, as on the robot): the loop closer on its own thread;
  the map is finished when its last keyframe is processed and the voxel map rebuilt at the final
  poses. The goal is to be done when the walk is.

Before (main after #34): deterministic **429 s**: front end + estimator 141 s, loop closer 243 s,
of which the voxel map was two thirds (integration 75 s, rebuilds 89 s; three rebuilds of 181,
237 and 309 scans as the loop corrections came in). Live-paced **392 s**: the loop closer needed
297 s of work for 279 s of data and caught up 112 s after the walk.

* **#10, a thread for the voxel map.** It needs only the keyframe's optimized pose from the loop
  closer (theory ch. 10 §8.3). The loop-closure thread kept 111 s of work (describe, place
  recognition, graph, persistence): far below real time. But integration per scan doubled
  (240 → 500 ms) from CPU contention, and the voxel thread finished 64 s after the walk: a stale
  sliced rebuild (started at a 0.24 m correction, 143 s long) had to finish before the 1.04 m
  correction that arrived meanwhile could be rebuilt (27.6 s blocking).
* **#11, restart stale rebuilds.** Now the newest correction restarts the running rebuild (five
  restarts on this loop) instead of queueing behind it.
* **#12, whole-tree walks.** The new per-stage timing (`node_stats.json: voxel_integration`)
  showed maintenance as the largest stage: inner-node refresh + pruning every 10 scans, ~1.2 s per
  call on this map. And the map statistics asked OctoMap for its memory use, which counts every
  leaf, at every map publish, under the voxel lock: that, not serialization, was most of the map
  thread's 800 ms per publish.

Big office loop, live-paced, Foxglove on (laptop):

| | run incl. catch-up | loop-closure thread | voxel integration (310 scans) | of it maintenance | map publish median | loops | end − start |
|---|---|---|---|---|---|---|---|
| before (#34) | 392 s | 297 s (all) | 95 s | — | 610 ms | 31 | 0.021 m |
| + voxel thread (#10) | 343 s | 111 s | 156 s | 38 s | 805 ms | 33 | 0.032 m |
| + restart stale rebuilds (#11) | 337 s | 110 s | 169 s | 38 s | 821 ms | 34 | 0.039 m |
| **+ maintenance (#12)** | **316 s** | 115 s | **91 s** | **12 s** | **104 ms** | 31 | 0.048 m |

Deterministic replay of the same bag: **429 → 392 s** (loop closer 243 → 208 s; same trajectory,
same 28 loops).

What is left of the 316 s: ~5 s start-up, the 279 s walk, 3 s until the node notices the end,
and **~26 s finishing the voxel map**. The walk ends where it started, so the last loop
corrections land in its final seconds, and every scan has to be re-integrated at the corrected
poses once more (312 scans, ~85 ms each with the CPU to itself; the tree updates are
single-threaded). Everything else keeps up with the walk. Next lever: rebuild in parallel by
octree octant (separate trees per octant, transplanted at the swap), which would cut that tail
to a few seconds and the background rebuild CPU with it.

**#13, localization only** (`mapping.localization_only`, node parameter `localization_only`):
the loaded map is frozen. Keyframes still relocalize and match the map's keyframes (the map's
poses held fixed) and get odometry nodes in the graph; nothing is integrated into the voxel map,
no persistence or map-point changes, and saving refuses. EuRoC / TUM-VI map → query pairs on
gpubox (`tools/relocalization_report.py --localization-only --maps-from …`, the same maps):

| | cross-session RMSE (13 pairs) | relocalization time | loop closer (sum) | wall time (sum) |
|---|---|---|---|---|
| mapping mode | 0.012–0.176 m | 1.1–34.3 s | 1101 s | 1662 s |
| localization only, map matches only | MH_03 0.042 → 0.062 m, MH_04 0.176 → 0.195 m (27 → 2 loops) | identical | 428 s | 994 s |
| **localization only + loops within the session** | **identical on every pair** | identical | **725 s (−34 %)** | **1275 s (−23 %)** |

Matching only the map was 60 % cheaper but lost accuracy where the queries fly outside the
mapped area (MH_03–05): there the frozen map offers nothing to match, so the odometry drifted.
Loops within the session correct that drift and change nothing in the map, so they stay.

The big office loop replayed live-paced in the saved `bigoffice2` map (4116 keyframes, two
sessions), laptop, Foxglove on:

| | run | relocalized | loop-closure thread | voxel thread | map matches + loops |
|---|---|---|---|---|---|
| mapping in the loaded map | 290 s | at once (133 inliers) | 166 s | ~160 s (disparity, integration, rebuilds) | 205 |
| **localization only** | 289 s | at once (132 inliers) | **109 s (−34 %)** | **none** | 215 |

Both keep up with the walk. The two modes' map-frame trajectories differ by 2.1 cm (median),
28 cm (p95): mapping mode refines the map as it goes, localization holds it. Caveat of the
replay, not of the mode: loading the map takes ~13 s, and the frames played meanwhile are
dropped (410 in both runs), so these runs start 13 s into the bag.

## What did not help

* **Isolated benchmarks overstate in-node gains.** The strip detector was 2× faster in a
  stand-alone benchmark but only 1.3× inside the node, where the tracker, the smoother and the loop
  closer compete for the same 4 MB of L3. Measure in the node.
* **Strip height** (24, 64 or 128 rows) made no measurable difference.
* **Fewer keyframes everywhere.** 0.2 s is fine for a hand-held or ground-robot camera but not for
  fast EuRoC flights. 0.25 s lost the office2 loop.
* **Pipelining offline.** It gains only 5 % while loop closure runs inline (see #5).
* **Compiler flags** (see #6): `-O2`, `-O3` and LTO are equal, and AVX2 gains ~1 % end to end.
* **Sparser map keyframes with unchanged pose-graph sigmas** (see #7): +17 % final ATE until the
  odometry edges' sigmas grew with the span.

## Open levers

* **Loop closure off the critical path in replays.** Replays and `run_vio` run loop closure
  inline, so results do not depend on thread timing. A deterministic asynchronous loop closer
  would let replays approach live speed: its corrections would be applied a fixed number of
  keyframes later, as the pipelined estimator does with its feedback.
* **Localization-only mode** (ROADMAP M6). In a saved map, the loop closer's per-keyframe work
  (description, voxels, persistence, ~150 ms on the laptop) is spent extending the map. With the
  map frozen, only relocalization and map-relative matches remain.
* **GPU** (gpubox, Jetson): stereo disparity (VPI / CUDA SGBM), ORB on CUDA, nvblox for the voxel
  map. These are the loop closer's biggest stages.
* **A rare non-determinism under load.** In one of 36 regression runs on gpubox (8 runs in
  parallel), the sequential code produced a trajectory that differed from two reruns of the same
  code and from `main`. Those three agreed byte for byte. Suspect: GTSAM's threaded (TBB)
  elimination. Not yet tracked down; single replays have always been identical.
