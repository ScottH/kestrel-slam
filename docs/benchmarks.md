# Benchmarks

Only **measured** numbers go here, each with the commit, configuration and command that produced
it, so anyone can reproduce them with Docker. Comparisons with other systems will be added from
their papers' tables, with citations, never from memory.

## How to reproduce

```bash
export KESTREL_DATA_DIR=~/code/kestrel_slam/data   # datasets under $KESTREL_DATA_DIR/datasets
docker compose run --rm build
docker compose run --rm shell /ws/src/kestrel_slam/tools/regression_report.py   # all registered sequences
```

TUM-VI "euroc" exports (512×512, 16-bit) are available from
`https://cdn2.vision.in.tum.de/tumvi/exported/euroc/512_16/dataset-room<N>_512_16.tar`
(≈ 1.7 GB each, ~5 MB/s). Extract to `$KESTREL_DATA_DIR/datasets/tumvi/room<N>_512_16/`.

## Regression testing

One script produces the summary table for every registered dataset, the same way every time,
and compares it with the accepted baseline:

```bash
export KESTREL_DATA_DIR=~/code/kestrel_slam/data
docker compose run --rm build
docker compose run --rm shell /ws/src/kestrel_slam/tools/regression_report.py
```

* **Registry:** `tools/benchmarks.yaml` lists the sequences (dataset folder, config, group) and
  the regression tolerances. **To add a dataset**, add one line there. Sequences whose data is
  missing on a machine are skipped and listed as such.
* **Report:** each run writes `$KESTREL_DATA_DIR/results/regression/reports/<date>_<commit>/`
  with `report.md` (summary table with mean/median/max rows plus the regression check),
  `summary.json` (all numbers, commit, machine) and per-sequence results (trajectories,
  `loops.txt`, plots). `results/regression/latest.md` is always the newest report.
* **Baseline:** `tools/regression_baseline.json` (committed) holds the accepted numbers. A
  sequence **regresses** if ATE (VIO or final SLAM) grows by more than 15 % (or 5 mm, whichever
  is larger) or if it gains resets or wrong loops. The script then exits with code 1, so it can
  gate merges. After an intentional change, accept the new numbers with `--update-baseline` and
  commit the baseline together with the change that caused it.
* Options: `--sequences A B` (subset), `--skip-run` (re-score existing results), `--no-fail`,
  `--starts 0 4 8` (see below), `--jobs N` (N runs at a time on many-core machines; results are
  identical, timing columns then include the shared load).
* **Single runs are a regression guard; decisions need averaged runs.** Odometry drift over a
  long sequence is chaotic: a harmless change can move one sequence's VIO ATE by ±50 %, while the
  mean over all sequences barely moves. The baseline (single run, start frame 0) catches gross
  regressions. To judge whether an algorithm change is *better*, run `--starts 0 4 8` for the
  old and the new version and compare the averages, as was done for M4 (theory ch. 07 §3.2).

### Quick regression test in CI

Every push runs `regression_report.py --ci` after the unit tests. It uses the first 40 s of TUM-VI
room1 (800 stereo frames, about 20 loop closures). On a GitHub runner the step takes about 60 s, and the numbers match the laptop baseline to the millimetre.

* **Data:** clip + vocabulary in one archive, the release asset
  [`ci-data-v1`](https://github.com/ScottH/kestrel-slam/releases/tag/ci-data-v1). CI checks its
  SHA-256 (pinned in `.github/workflows/ci.yml`) and caches it. To run it locally:
  ```bash
  curl -fL -o kestrel_ci_data.tar.gz \
    https://github.com/ScottH/kestrel-slam/releases/download/ci-data-v1/kestrel_ci_data.tar.gz
  tar -xzf kestrel_ci_data.tar.gz -C $KESTREL_DATA_DIR      # datasets/ci/... + vocabulary/
  docker compose run --rm shell /ws/src/kestrel_slam/tools/regression_report.py --ci
  ```
* **Checks:** each sequence passes or fails on its own, against `tools/regression_baseline_ci.json`
  and the `ci_tolerances` (ATE +25 % or +1 cm; no new wrong loops or resets; at least half the loop
  closures). The clip runs **twice**, and the trajectories and loops must be byte-identical. Timing
  is reported but not checked. The report is attached to the CI run as the `regression-report`
  artifact.
* **Changing the clip:** run `tools/make_ci_clip.py` (deterministic archive), publish it as a new
  release (`ci-data-v2`), update `CI_DATA_URL` / `CI_DATA_SHA256` in `ci.yml` and
  `ci_sequences`, then run `regression_report.py --ci --update-baseline`.
* **An intentional change in results** (better or worse) needs `--ci --update-baseline`
  committed in the same PR, just like the full baseline.

Timing columns are machine-dependent (the report records CPU and core count). Compare timings only
between reports from the same machine.

Metrics (`tools/evaluate.py`, evo):

* **ATE RMSE**: absolute trajectory error after SE(3) Umeyama alignment (no scale: stereo knows
  metric scale).
* **RPE 1 m**: relative translation error over 1 m segments (drift per metre).

## M8: sliced voxel rebuild (added 2026-12-01)

EuRoC MH_04 on the laptop (gpubox is ~2.5× faster), same binary, `mapping.voxel_rebuild_scans_per_keyframe`:

| | Blocking (0) | Sliced (1, **default**) |
|---|---:|---:|
| Worst frame | 23.6 s | **2.1 s** |
| Frame p99 | 510 ms | **448 ms** |
| Trajectory | — | identical |

The sliced map equals the blocking rebuild exactly (`test_voxel_map`,
`SlicedRebuildEqualsBlockingRebuildAndKeepsServing`). Theory ch. 10 §8.2.
## M3/M13: standstill and information-based keyframes (added 2026-12-01)

12 sequences × start frames 0 / 4 / 8, one binary (`--set`); theory ch. 06 §8.1:

| Mean | Off | Standstill + keyframes by information (**default**) |
|---|---:|---:|
| ATE VIO | 8.6 cm | 9.0 cm |
| ATE SLAM final | 3.1 cm | **3.0 cm** |
| Loops > 0.2 m off | 0.3 | 0.3 |
| Frame time, median | 49.4 ms | **34.0 ms (−31 %)** |

The VIO difference (+4 mm) is within the run-to-run spread (single runs move ±50 %); SLAM is
slightly better and the computation drops by a third. TUM-VI is handheld and never still: the
standstill part changes nothing there. Synthetic
stop-and-go with a passer-by (`test_vio_estimator`): drift while stopped 9.7 → 1.9 cm,
keyframes during the 15 s stop 145 → 14, 0 false standstills while moving.

## M9/M10: odometry covariance (added 2026-11-30)

`/odom` now carries the VIO window's marginal covariance, computed off the tracking thread
(~20 ms per snapshot, every 0.5 s) and propagated to IMU rate (theory ch. 06 §6.1–6.2,
`docs/ros.md`). On the CI clip: position σ 0.3 → 2.8 cm, yaw σ 0.3 → 0.65° over 40 s; known on
100 % of `/odom` messages (`tools/ros_replay_check.py`).

Writing the covariance test found **fake information**: world-frame safety priors on every
landmark held the window's absolute yaw and position. Yaw σ fell below its own start prior (0.56°
< 0.57°). The prior is now relative to the keyframe that first saw the landmark. Accuracy
A/B, 12 sequences × start frames 0 / 4 / 8, one binary (`--set
estimator.landmark_prior_relative=false`):

| Mean | World-frame prior | Relative prior (**default**) |
|---|---:|---:|
| ATE VIO, SE(3) / 4-DoF | 8.8 / 9.1 cm | **8.6 / 8.9 cm** |
| ATE SLAM final, SE(3) / 4-DoF | **2.9 / 3.1 cm** | 3.1 / 3.2 cm |
| Loops off by > 0.2 m | 0.7 | **0.3** |
| Loop precision | 0.995 | **0.998** |

Odometry is slightly better and the SLAM result within noise (MH_02 accounts for most of the
difference); the reported uncertainty is honest. Mean peak RAM in these runs: 778 MB (1133 MB
before the voxel-map fixes).

## M10: voxel map time and memory (added 2026-11-30)

`main` vs. this change, gpubox, two runs at a time (theory ch. 10 §8.1 lists the causes):

| | MH_04 | MH_01 | V1_02 |
|---|---|---|---|
| Peak RAM | 1870 → **1059 MB** | 1403 → **960 MB** | 681 → **499 MB** |
| RAM growth | 871 → **314 MB/min** | 278 → **248 MB/min** | 226 → **104 MB/min** |
| Worst frame | 35.5 → **9.3 s** | 46.9 → **11.0 s** | 0.23 → 0.18 s |
| Frame p99 | 363 → **207 ms** | 353 → **263 ms** | 187 → **130 ms** |
| Rebuilds | 32–35 → **8–9 s** | 32 / 46 → **8 / 11 s** | (none) |
| Integration median / p95 | — → **71 / 207 ms** | — → **57 / 147 ms** | — → **26 / 67 ms** |

Map quality (`tools/voxel_report.py`): V1_02 precision 92.0 → 91.9 %, completeness 38.3 → 38.2 %;
static-pair false changes room1→room2 18 → 14 events (0 regions), MH_01→MH_02 65 → 37 events
(object-sized regions 0 → 0). The 15 ms integration target is not met in large halls; the
remaining fixes are structural (submaps, hashed projective integration).
## M10: loop closure robustness (added 2026-11-30)

The Handbook review suggested PCM, GNC and an honest loop covariance (theory ch. 08 §6). The new
metrics decided what to do first:
* **every "wrong" loop was the right place, measured imprecisely** (0.21–0.23 m off, few inliers),
  so PCM, which rejects mutually inconsistent wrong *places*, would not touch them;
* **the 6-DoF graph tilted MH_02** (4-DoF SLAM ATE 10.3 cm vs. odometry 4.9 cm).

12 sequences × start frames 0 / 4 / 8, one binary, config switches (`--set`):

| Mean | Before | + attitude factors | + PnP covariance (uncalibrated) | + length term + σ cap (**now**) |
|---|---:|---:|---:|---:|
| SLAM ATE, SE(3) aligned | 3.3 cm | 3.3 cm | 2.9 cm | **2.9 cm** |
| SLAM ATE, 4-DoF aligned | 4.5 cm | 3.4 cm | 3.1 cm | **3.1 cm** |
| Loops off by > 0.2 m (sum over 12 sequences, mean over starts) | 1.7 | 1.3 | 2.4 | **0.7** |
| Loop precision | 0.988 | 0.989 | 0.986 | **0.995** |
| Loops within 3σ of their predicted error | (fixed σ) | | 0.70 | **0.84** |
| Revisits found | 0.90 | 0.90 | 0.90 | 0.90 |

MH_02 4-DoF SLAM ATE: 10.3 → 3.8 cm. MH_01: 6.0 → 2.7 cm. The covariance was fitted against
2950 loops (median |e|/σ 1.53, a consistent 3-D Gaussian gives 1.54). The remaining 16 % outside
3σ are the heavy tail that the χ² check and the σ cap are for. PCM / GNC stay on the roadmap
for perceptual aliasing (D10), where wrong *places* will appear.

## M10: metrics beyond ATE (added 2026-11-30)

`tools/regression_report.py` now prints a second table, **Drift, robustness, loops and
resources**, defined in `tools/metrics.py` (SLAM Handbook §II.3 and §18.8: judge a system from
several perspectives, not by one aligned ATE). Single runs, gpubox, 12 parallel jobs (timing
includes the shared load), commit before any M10 fix:

| Sequence | ATE 4-DoF VIO | ATE 4-DoF SLAM | Drift 5 m | Drift 5 m | Tracking | Loop precision | Loop recall | Revisits found | ms p99 | ms max | Peak RAM | RAM growth |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| tumvi_room1 | 0.096 m | 0.022 m | 0.80 % | 0.145 °/m | 100 % | 1.000 | 0.15 | 0.88 | 349 | 446 | 750 MB | 153 MB/min |
| tumvi_room4 | 0.049 | 0.043 | 0.76 | 0.232 | 100 | 1.000 | 0.13 | 0.86 | 323 | **6 345** | 653 | 136 |
| tumvi_room6 | 0.073 | 0.019 | 0.69 | 0.192 | 100 | 0.983 | 0.15 | 1.00 | 367 | 438 | 728 | 136 |
| euroc_MH_01 | 0.071 | 0.031 | 1.63 | 0.086 | 100 | 0.984 | 0.09 | 1.00 | 478 | **58 230** | 1 422 | 250 |
| euroc_MH_02 | 0.053 | **0.075** | 0.86 | 0.075 | 100 | 1.000 | 0.06 | 0.75 | 509 | 772 | 1 335 | 310 |
| euroc_MH_04 | 0.081 | 0.074 | 2.20 | 0.117 | 100 | 0.939 | 0.11 | 1.00 | 546 | **55 006** | 1 893 | **844** |
| **mean (12)** | 0.088 | 0.040 | 1.32 | 0.151 | 100 | 0.992 | 0.13 | 0.90 | 409 | 20 493 | 1 107 | 311 |

What the new columns found that the old table hid:

1. **Stalls of up to a minute.** The voxel map's full rebuild after a loop correction (theory
   ch. 10 §8) re-integrates every stored scan, at ~260 ms each: 211 scans took 55 s (MH_03),
   261 scans 67 s. The cost grows with the map, without bound. → faster voxel map (M8/M10).
2. **Unbounded memory.** RAM grows 130–840 MB per minute. An ablation on MH_04 attributes it:
   | MH_04 | Peak RAM | Growth |
   |---|---:|---:|
   | everything on | 1 869 MB | 867 MB/min |
   | voxel map off | 498 | 158 |
   | persistence off | 1 890 | 885 |
   | loop closure (and with it the maps) off | 265 | 16 |

   The voxel map's per-voxel change tracking is ~75 % of it: it keeps a record for every voxel
   any ray passed through. Weeks of operation need this bounded. → M8/M10.
3. **The pose graph tilts the map on MH_02.** With yaw + translation alignment only, SLAM is
   *worse* than the odometry (7.5 vs. 5.3 cm), while the SE(3)-aligned ATE (2.6 cm) hid it by
   rotating roll and pitch away. The 6-DoF pose graph lets loop edges pull roll/pitch, which the
   VIO observes from gravity (theory ch. 08's pitfall list). → loop closure robustness (M5).
4. **Loop recall.** 13 % of the keyframes that truly revisit a place get a verified loop. That is
   by design (temporal consistency, one verification at a time), but **revisits found** (returns
   with at least one loop) is only 75 % on MH_02/03/05 and V1_02. Some returns are missed
   entirely.

Drift over 5 m: 0.7–0.9 % on TUM-VI, 0.9–2.4 % on EuRoC; tracking 99.9–100 % everywhere (the few
missing frames are before initialization).

## M8: dense voxel map and change detection

`tools/voxel_report.py` and the 12-sequence regression on gpubox (i7-12700K), 2026-11-29.

![EuRoC V1_02: the Nav2 grid and the voxel map](images/m8_euroc_V1_02_map.png)

*EuRoC V1_02 (`tools/render_map.py`). Left: the 2-D occupancy grid Nav2 gets (`grid.pgm`). The
walls are black, the free floor white, and the obstacles in the room are in the middle. Right:
108 k occupied voxels from above, coloured by height. The stripes in the grid along walls far from
the path come from rays grazing those walls, which alternately hit and pass adjacent voxel rows;
a costmap's inflation covers them.*

**Geometry against a laser scan** (EuRoC V1_02, Leica MS50 point cloud of the room):

| Occupied voxels | Within 10 cm of the scan | Median distance | Scanned surface (≤ 4 m from the path) mapped |
|---|---|---|---|
| 108 395 | **92.0 %** | **4.0 cm** | 38.3 % |

**False changes in unchanged scenes** (second recording started in the first one's saved map,
voxels included; every change is false):

| Map → query | Change events | Regions ≥ 5 voxels (per 100 m²) | Object-sized regions (per 100 m²) |
|---|---|---|---|
| TUM-VI room1 → room2 | 18 | 0 (0.00) | 0 (0.00) |
| EuRoC MH_01 → MH_02 | 65 | 2 (2.72) | 0 (0.00) |

* **Without the neighbourhood test** (theory ch. 10 §6.1) the same pairs gave **11 876 and 7 317
  events and 305 / 217 regions**. A 2–3 cm cross-session pose error plus 6–10 cm of stereo depth
  noise shift every surface by about a voxel, so one side of every wall "appeared" and the other
  "disappeared". Requiring the neighbourhood within 15 cm to agree removed 99.8 % of them.
* The two remaining Machine Hall regions are thin vertical columns (0.1 × 0.1 m footprint, 3 m+
  away, all "appeared"): a pole or railing that stereo resolves only intermittently at that
  range. *Object-sized* (≥ 20 voxels, ≥ 0.2 m across) counts the size of things the map is meant
  to track. The strict count is reported too, and it does not meet the ≤ 1 per 100 m² target on
  Machine Hall.
* **Cost:** integrating one scan (≈ 25 k depth points, 5 cm voxels, 5 m range) takes 50–70 ms on
  gpubox and 130 ms on the laptop, at most 2 scans/s in the loop-closure thread. Single-session
  trajectory accuracy is unchanged on all 12 sequences, with the same median frame time. In
  *offline* runs the frame-time p95 rises (98 → 261 ms on gpubox), because integration and
  occasional full rebuilds run inline. Live, they run in the loop-closure thread.
* MCAP to open in Foxglove with `tools/foxglove/kestrel_layout.json`: re-create it with
  `run_vio /data/datasets/euroc/V1_02_medium <config> <out> --mcap <out>/v1_02.mcap`
  (`docs/visualization.md`).

## EuRoC MH_03–05 and V1_02 (added 2026-11-29)

Main at `6896f40`, same machine. The 8 earlier sequences reproduce their baselines exactly.

**Single session** (new baseline rows in `tools/regression_baseline.json`):

| Sequence | Path [m] | ATE VIO [m] | ATE SLAM online [m] | ATE SLAM final [m] | Loops | Wrong loops | Resets |
|---|---|---|---|---|---|---|---|
| euroc_MH_03_medium | 130.7 | 0.128 | 0.063 | 0.039 | 71 | 0 | 0 |
| euroc_MH_04_difficult | 91.6 | 0.080 | 0.073 | 0.066 | 33 | 2 | 0 |
| euroc_MH_05_difficult | 97.5 | 0.148 | 0.130 | 0.069 | 42 | 0 | 0 |
| euroc_V1_02_medium | 75.9 | 0.037 | 0.037 | 0.026 | 28 | 0 | 0 |

The "difficult" Machine Hall sequences (fast motion, dark sections) are the hardest data so far:
SLAM error 6.6–6.9 cm, and **2 wrong loops on MH_04**. No resets.

**Relocalization in an MH_01 map** (M6 exit check; `tools/relocalization_report.py`,
`tools/map_coverage.py`):

| Map → query | First mapped view [s] | Relocalized after [s] | After first view [s] | Cross-session RMSE [m] |
|---|---|---|---|---|
| MH_01 → MH_03 | 0.0 | 3.9 | **3.9** | 0.043 |
| MH_01 → MH_04 | 26.0 | 34.0 | **8.0** | 0.105 |
| MH_01 → MH_05 | 24.5 | 31.8 | **7.3** | 0.110 |

MH_04 and MH_05 start at MH_01's start (8–9 cm away) but facing elsewhere. For the first
25 s, no MH_01 keyframe sees what they see (*first mapped view*, from ground truth), so no
relocalizer could succeed earlier. Measured from the first mapped view, MH_03 meets the 5 s
target and the two difficult sequences take 7–8 s.

**Lifelong chain MH_01 → MH_02 → … → MH_05** (`tools/lifelong_report.py`, each session starting in
the previous one's map):

| # | Sequence | Relocalized after [s] | Cross-session RMSE [m] | Map: keyframes (with features) | Map file [MB] | False prunes |
|---|---|---|---|---|---|---|
| 2 | MH_02 | 1.1 | 0.034 | 3545 (465) | 25.9 | 0.14 % |
| 3 | MH_03 | 1.1 | 0.043 | 4941 (799) | 44.3 | 0.09 % |
| 4 | MH_04 | **5.7** | 0.069 | 6139 (1073) | 58.9 | 0.29 % |
| 5 | MH_05 | **5.7** | 0.073 | 7425 (1313) | 72.0 | 0.04 % |

In the chain, MH_04 and MH_05 relocalize **in 5.7 s instead of 32–34 s**. The map built by MH_02 and
MH_03 covers the views they start with. This is the point of multi-session mapping: every
session makes the map more useful for the next.

## M7: lifelong mapping (persistence filter)

`tools/lifelong_report.py` at commit `b2dc19a` (2026-11-29, same machine). Each session starts
in the map saved by the previous one (`--load-map` + `--save-map`), so evidence, pruning and
culling accumulate as on a robot running for days. The scenes are static, so **every pruned
point is a false prune**.

| Chain | # | Sequence | Relocalized after [s] | Cross-session RMSE [m] | Map: keyframes (with features) | Map: 3D points | Map file [MB] | Persistence observations | Pruned | Pruned fraction | ms/frame med / p95 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| tumvi_rooms | 1 | tumvi_room1 | (map) | – | 1380 (381) | 110729 | 17.1 | 313997 | 0 | 0.00 % | 25 / 200 |
| tumvi_rooms | 2 | tumvi_room2 | 1.1 | 0.026 | 2795 (502) | 144050 | 22.6 | 511958 | 76 | 0.01 % | 19 / 199 |
| tumvi_rooms | 3 | tumvi_room3 | 1.2 | 0.019 | 4230 (606) | 172361 | 27.7 | 383339 | 171 | 0.04 % | 81 / 196 |
| tumvi_rooms | 4 | tumvi_room4 | 1.1 | 0.021 | 5343 (782) | 218099 | 35.3 | 244982 | 95 | 0.04 % | 23 / 188 |
| tumvi_rooms | 5 | tumvi_room5 | 1.3 | 0.021 | 6804 (976) | 274110 | 44.3 | 426579 | 238 | 0.06 % | 94 / 230 |
| tumvi_rooms | 6 | tumvi_room6 | 1.2 | 0.022 | 8038 (1098) | 310861 | 50.4 | 324456 | 4773 | 1.47 % | 14 / 260 |
| euroc_machine_hall | 1 | euroc_MH_01_easy | (map) | – | 1888 (255) | 85462 | 14.0 | 118789 | 0 | 0.00 % | 66 / 235 |
| euroc_machine_hall | 2 | euroc_MH_02_easy | 1.1 | 0.034 | 3545 (465) | 149857 | 25.9 | 172074 | 245 | 0.14 % | 86 / 248 |

* **Relocalization and consistency survive the chain.** Every session relocalizes in 1.1–1.3 s,
  and the TUM-VI rooms stay at 1.9–2.6 cm cross-session error through session 6, measured through
  room1's alignment. The map does not degrade as sessions accumulate.
* **False prunes** are 0.01–0.14 % per session, except room6 at 1.47 %. All are below the M7
  exit's 2 %. room6's within-session loops are all accurate (0 of 49 off by > 0.2 m). The cause is
  open (roadmap M7).
* **Map size:** culling halves the first map (room1: 381 of 1380 keyframes keep features, 17 MB
  vs. 56 MB in M6). Later sessions add 100–200 keyframes each, because each TUM-VI room
  recording is a different handheld path with new viewpoints. Whether the size stays bounded on a
  *repeated* route is the D14 test.
* **Single sessions are unchanged:** the 8-sequence regression gives identical ATE on every
  sequence, and the cost is neutral (44 / 190 ms per frame median / p95 vs. 49 / 186 ms before
  M7). The CI clip matches its baseline and stays deterministic.
* **What the synthetic multi-day test showed** (`test_lifelong`, theory ch. 09 §4.1): re-detection
  with the ORB detector missed 57 % of unchanged points. Guided descriptors brought that to ≈ 1 %
  in simulation and **6–11 %** on these real sequences, against **37 %** with a single guided
  descriptor before the ±2 px neighbourhood.

## M6: multi-session maps and relocalization

`tools/relocalization_report.py` at commit `abd68f4` (2026-11-28, same machine). For each pair, the
first sequence is mapped (`run_vio --save-map`). The second starts in that map, held fixed
(`--load-map`), and must relocalize before its map-frame pose counts. "from frame N" starts the
query mid-sequence, already moving: a robot waking up somewhere in the map.

| Map | Query | Relocalized after [s] | Cross-session RMSE [m] | max [m] | rot RMSE [°] | Query ATE own [m] | Loops | Map file [MB] |
|---|---|---|---|---|---|---|---|---|
| euroc_MH_01_easy | euroc_MH_02_easy | 1.1 | 0.034 | 0.073 | 0.61 | 0.033 | 178 | 90 |
| euroc_MH_02_easy | euroc_MH_01_easy | 1.1 | 0.028 | 0.063 | 1.29 | 0.026 | 222 | 78 |
| tumvi_room1 | tumvi_room2 | 1.1 | 0.026 | 0.079 | 0.65 | 0.022 | 211 | 56 |
| tumvi_room1 | tumvi_room3 | 1.2 | 0.020 | 0.060 | 0.67 | 0.019 | 186 | 56 |
| tumvi_room1 | tumvi_room4 | 1.1 | 0.023 | 0.060 | 0.62 | 0.023 | 142 | 56 |
| tumvi_room1 | tumvi_room5 | 1.3 | 0.022 | 0.085 | 0.64 | 0.021 | 203 | 56 |
| tumvi_room1 | tumvi_room6 | 1.2 | 0.021 | 0.053 | 0.79 | 0.018 | 162 | 56 |
| euroc_MH_01_easy | euroc_MH_02_easy (from frame 1500) | 1.1 | 0.040 | 0.087 | 0.54 | 0.032 | 100 | 90 |
| tumvi_room1 | tumvi_room3 (from frame 1200) | 2.2 | 0.025 | 0.077 | 1.14 | 0.022 | 112 | 56 |
| tumvi_room1 | tumvi_room5 (from frame 1200) | 2.6 | 0.029 | 0.064 | 1.41 | 0.028 | 111 | 56 |

* **Cross-session RMSE** is the honest test of a shared frame. The map session is aligned to its
  ground truth once, and the query's map-frame keyframes go through the *same* transform, with no
  re-alignment. EuRoC Machine Hall and the TUM-VI rooms each share one ground-truth frame, which
  makes this possible.
* **All 10 pairs relocalize within 1.1–2.6 s**, well inside the 5 s target. Joining the map costs
  almost nothing: the cross-session error (2.0–4.0 cm) is within about 1 cm of each query's own
  re-aligned ATE.
* The first version accepted two agreeing matches 0.1 s apart. On room5 started mid-motion, with the
  VIO still unconverged after a moving start, it relocalized **15° off (38 cm)**, and the fixed map
  then rejected all 168 later correct loops. Requiring the two matches to be ≥ 1 s apart
  (theory ch. 08 §7.1) fixed it (2.9 cm) and costs about 1 s of relocalization time.
* Map files: 56–90 MB per sequence (≈ 50 kB per keyframe, all of them kept). Keyframe culling
  comes with M7.
* EuRoC MH_03–05 (roadmap M6 exit) are registered and run as soon as their data is present.

## M4: dynamic-object handling

### Clean data — new regression baseline

Generated by `tools/regression_report.py --update-baseline` at commit `89c5731`
(2026-11-28, same machine as M5); stored as `tools/regression_baseline.json`. M4 is on by default.

| Sequence | Path [m] | ATE VIO [m] | ATE SLAM online [m] | ATE SLAM final [m] | Loops | Wrong loops | Resets |
|---|---|---|---|---|---|---|---|
| tumvi_room1 | 146.4 | 0.096 | 0.033 | 0.022 | 143 | 0 | 0 |
| tumvi_room2 | 141.0 | 0.120 | 0.033 | 0.025 | 154 | 0 | 0 |
| tumvi_room3 | 135.0 | 0.060 | 0.023 | 0.019 | 159 | 0 | 0 |
| tumvi_room4 | 68.3 | 0.048 | 0.030 | 0.023 | 62 | 0 | 0 |
| tumvi_room5 | 131.3 | 0.124 | 0.030 | 0.022 | 150 | 0 | 0 |
| tumvi_room6 | 66.9 | 0.073 | 0.023 | 0.018 | 121 | 2 | 0 |
| euroc_MH_01_easy | 80.5 | 0.061 | 0.052 | 0.031 | 64 | 1 | 0 |
| euroc_MH_02_easy | 73.4 | 0.035 | 0.031 | 0.026 | 28 | 0 | 0 |
| **mean** | | 0.077 | 0.032 | 0.023 | | 3 (total) | 0 |

Averaged over 3 start frames (`--starts 0 4 8`), the fair comparison with M5 (theory ch. 07
§3.2): VIO ATE **8.9 → 8.1 cm**, SLAM final **2.5 → 2.4 cm**. Per sequence, single runs move by
up to ±50 % (chaotic drift); room1 VIO is consistently worse with M4 (6.9 → 11.0 cm averaged)
while its SLAM result is unchanged.

### A large object crossing the view — ablation

`tools/dynamic_ablation.py` at commit `89c5731`. The injected object (`run_vio
--inject-dynamic`, `kestrel/eval/dynamic_overlay.hpp`) is a textured panel 1.5 m away, 40 % × 60 %
of the image, stereo-consistent, crossing in 4 s every 10 s.

| Sequence | Variant | ATE VIO [m] | ATE SLAM final [m] | Resets | Outliers | Factors removed | Heat-blocked image [%] | Loops | Wrong loops |
|---|---|---|---|---|---|---|---|---|---|
| tumvi_room1 | clean | 0.096 | 0.022 | 0 | 1375 | 16568 | 0.0 | 143 | 0 |
| tumvi_room1 | off | 3.002 | 3.219 | 0 | 6735 | 0 | 0.0 | 35 | 0 |
| tumvi_room1 | on | 0.134 | 0.038 | 0 | 1943 | 14206 | 0.0 | 109 | 0 |
| tumvi_room1 | oracle | 0.090 | 0.021 | 0 | 1159 | 12201 | 0.0 | 110 | 0 |
| tumvi_room2 | clean | 0.120 | 0.025 | 0 | 1944 | 25327 | 0.0 | 154 | 0 |
| tumvi_room2 | off | 1.037 | 0.996 | 0 | 10501 | 0 | 0.0 | 12 | 0 |
| tumvi_room2 | on | 0.121 | 0.035 | 0 | 3807 | 24290 | 0.0 | 131 | 0 |
| tumvi_room2 | oracle | 0.151 | 0.024 | 0 | 1779 | 21014 | 0.0 | 132 | 0 |
| tumvi_room4 | clean | 0.048 | 0.023 | 0 | 1157 | 13395 | 0.0 | 62 | 0 |
| tumvi_room4 | off | 1.434 | 1.681 | 0 | 5464 | 0 | 0.0 | 17 | 0 |
| tumvi_room4 | on | 0.049 | 0.023 | 0 | 1068 | 9706 | 0.0 | 50 | 0 |
| tumvi_room4 | oracle | 0.056 | 0.026 | 0 | 984 | 10170 | 0.0 | 48 | 1 |
| euroc_MH_01_easy | clean | 0.061 | 0.031 | 0 | 1759 | 28673 | 0.0 | 64 | 1 |
| euroc_MH_01_easy | off | 0.386 | 0.131 | 0 | 2217 | 0 | 0.0 | 35 | 1 |
| euroc_MH_01_easy | on | 0.065 | 0.042 | 0 | 1832 | 20933 | 0.0 | 45 | 1 |
| euroc_MH_01_easy | oracle | 0.060 | 0.037 | 0 | 1555 | 23086 | 0.0 | 38 | 1 |

*clean*: original images, M4 on. *off*: injected object, M4 off (= M3). *on*: injected object,
M4 on. *oracle*: injected object plus its true pixels as external mask (perfect segmentation).

* **M3 is pulled away by the object** (1–3 m ATE on TUM-VI, 13 cm on EuRoC). **M4 stays within a
  few cm of the clean run**: SLAM final 2.3–4.2 cm vs. 2.2–3.1 cm clean, no resets, no new wrong
  loops. The oracle mask closes most of the remaining gap, which is the case for adding
  segmentation (roadmap M4, ONNX plug-in).
* Loop closures drop by 15–30 % while the object covers part of the image (it hides the places
  being recognized); none of the extra ones are wrong.
* The heat grid never activates here (`Heat-blocked image` 0 %). The object's tracks are dropped
  by the front-end's RANSAC and the estimator's gates before enough of them are flagged in one cell.

## M5: SLAM (VIO + loop closure) — regression baseline (superseded by M4)

Generated by `tools/regression_report.py` at commit `3f5dd82` (2026-11-27) on an AMD Ryzen 7 PRO
3700U (8 cores) inside Docker; stored as `tools/regression_baseline.json`. Vocabulary trained on
EuRoC MH_01+MH_02 (`train_vocabulary`); TUM-VI is evaluated on places it was not trained on.

| Sequence | Group | Path [m] | ATE VIO [m] | ATE SLAM online [m] | ATE SLAM final [m] | RPE/m VIO [m] | Loops | Wrong loops | Resets | ms/frame med | ms/frame p95 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| tumvi_room1 | TUM-VI | 146.4 | 0.063 | 0.034 | 0.024 | 0.019 | 135 | 0 | 0 | 17.1 | 137.3 |
| tumvi_room2 | TUM-VI | 141.0 | 0.183 | 0.034 | 0.026 | 0.019 | 152 | 0 | 0 | 17.9 | 140.0 |
| tumvi_room3 | TUM-VI | 135.0 | 0.069 | 0.027 | 0.022 | 0.016 | 152 | 0 | 0 | 18.3 | 132.1 |
| tumvi_room4 | TUM-VI | 68.3 | 0.049 | 0.026 | 0.021 | 0.020 | 60 | 0 | 0 | 18.6 | 112.5 |
| tumvi_room5 | TUM-VI | 131.3 | 0.115 | 0.024 | 0.019 | 0.018 | 142 | 0 | 0 | 19.8 | 130.0 |
| tumvi_room6 | TUM-VI | 66.9 | 0.065 | 0.027 | 0.024 | 0.021 | 121 | 3 | 0 | 18.2 | 137.7 |
| euroc_MH_01_easy | EuRoC | 80.5 | 0.065 | 0.050 | 0.037 | 0.023 | 63 | 1 | 0 | 61.3 | 403.6 |
| euroc_MH_02_easy | EuRoC | 73.4 | 0.043 | 0.034 | 0.021 | 0.018 | 30 | 0 | 0 | 95.1 | 345.9 |
| **mean** | | 105.3 | 0.081 | 0.032 | 0.024 | 0.019 | 106.9 | 0.5 | 0.0 | 33.3 | 192.4 |
| **median** | | 105.9 | 0.065 | 0.030 | 0.023 | 0.019 | 128.0 | 0.0 | 0.0 | 18.5 | 137.5 |
| **max** | | 146.4 | 0.183 | 0.050 | 0.037 | 0.023 | 152 | 3 | 0 | 95.1 | 403.6 |

* SLAM beats odometry on every sequence: mean ATE 8.1 cm (VIO) → 3.2 cm online → 2.4 cm with the
  final pose graph, zero resets.
* 4 imprecise loops remain (room6: 3, MH_01: 1) — right place, 0.2–0.4 m off. Tracked in the
  roadmap (M5, loop precision).
* The p95 frame time includes inline loop closure (offline mode, for reproducibility). Live,
  loop closure runs in its own thread (`--async`); measuring that latency is an open M5 item.
  EuRoC (752×480) is also slower per frame than TUM-VI (512×512).

## M3: stereo-inertial odometry (VIO only, no loop closure)

Commit: branch `m3` (2026-11-26) · config `kestrel_core/config/tumvi_512.yaml` · x86 laptop CPU
inside Docker.

| Sequence | Path [m] | ATE RMSE [m] | RPE 1 m [m] | Resets | ms / frame (median) |
|---|---|---|---|---|---|
| room1 | 146.4 | 0.063 | 0.019 | 0 | 27.9 |
| room2 | 141.0 | 0.183 | 0.019 | 0 | 28.1 |
| room3 | 135.0 | 0.069 | 0.016 | 0 | 27.8 |
| room4 | 68.3 | 0.049 | 0.020 | 0 | 30.1 |
| room5 | 131.3 | 0.115 | 0.018 | 0 | 38.4 * |
| room6 | 66.9 | 0.065 | 0.021 | 0 | 25.1 |
| **mean** | | **0.091** | **0.019** | **0** | |

\* room5 ran while another dataset was being extracted, so its timing is inflated.

Notes

* All six sequences run to completion with zero resets. Drift per metre is consistent
  (1.6–2.1 cm).
* room2's larger ATE is accumulated drift in its inner loops (peak 34 cm). The estimate keeps the
  correct shape throughout. Loop closure (M5) is what removes this kind of error.
* TUM-VI cameras run at 20 Hz, so 28 ms/frame is real-time with margin. The keyframe solve is
  the largest cost (median ≈ 28 ms) and is the first target for M10 performance work.

### EuRoC (machine hall)

Config `kestrel_core/config/euroc.yaml` (dataset calibration, default front end). Full sequences
from frame 0; both start with the drone being picked up, which the motion-aware initialization
detects.

| Sequence | Path [m] | ATE RMSE [m] | RPE 1 m [m] | Resets | ms / frame (median / p95) |
|---|---|---|---|---|---|
| MH_01_easy | 80.5 | 0.065 | 0.023 | 0 | 39.1 / 94.5 |
| MH_02_easy | 73.4 | 0.043 | 0.018 | 0 | 39.5 / 91.5 |

At 752×480 the p95 frame time (~92 ms) exceeds the 50 ms budget of 20 Hz: the keyframe solve
(median ≈ 50 ms) is the bottleneck. Performance work is scheduled (M10). Reproduce with
`run_vio /data/datasets/euroc/MH_01_easy /ws/src/kestrel_slam/kestrel_core/config/euroc.yaml
/data/results/euroc_MH_01_easy` and `tools/evaluate.py`.

### Tuning log (room1)

| Change | ATE RMSE | Notes |
|---|---|---|
| First run | 0.082 m | 20 resets (cheirality → indeterminate landmarks) |
| + weak landmark prior (5 m) | 0.061 m | 0 resets |
| + motion-aware static init (no bogus gyro bias when starting in motion) | 0.072 m | correct init; RPE 1.97 → 1.85 cm |
| + front end FB 1.0 px, RANSAC 2.0 px (CLAHE on) | **0.063 m** | |
| (front end without CLAHE) | 0.120 m | ~25 % fewer stereo matches; rejected |

### Front end on real images (room1, `run_frontend`)

| Setting | Feature age in view (median, frames) | Stereo matches / frame | Tracks lost / frame | ms / frame |
|---|---|---|---|---|
| defaults (CLAHE, FB 0.5 px, RANSAC 1 px) | 5 | 114 | 26 % | 22 |
| no CLAHE, FB 1.0, RANSAC 2.0 | 7 | 85 | 18 % | 13 |
