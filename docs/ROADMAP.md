# Turkey SLAM — Roadmap & Checklist

This is the **working checklist** for taking Turkey from scaffolding to a solid, field-tested
SLAM system. [DEV_PLAN.md](DEV_PLAN.md) explains *why* each piece exists and how it is designed;
this file tracks *what is done* and *what is next*.

**How to use it**

* Tick boxes (`- [x]`) in the same PR that delivers the item, so the checklist always matches `main`.
* Every milestone has four lists:
  * **Build**: features to implement.
  * **Verify**: automated tests that must pass in `docker compose run --rm test`.
  * **Data**: recordings it needs.
  * **Exit**: the measurable bar for calling it done.
* Data IDs (**D1**, **D2**, …) refer to [§ Real-world data collection](#real-world-data-collection).
  Field-test IDs (**F1**, …) refer to [§ Field testing](#field-testing).
* Numbers in **Exit** criteria are starting targets. Adjust them in a PR, with the evidence, if
  data shows they are unrealistic.

## Status at a glance

| Milestone | Scope | Status |
|-----------|-------|--------|
| M0 | Scaffolding, Docker, capture tool, theory docs | ✅ merged (PR #2) |
| M1 | Sensor models on GTSAM + OpenCV (IMU, stereo rectification) | ✅ merged (PR #3) |
| M2 | Stereo front-end | ✅ merged (PR #4); real-data exit check pending |
| M3 | Sliding-window VIO (GTSAM fixed-lag smoother) | ✅ merged (PR #5) |
| M4 | Dynamic-object robustness | 🟡 built and verified on simulated + injected objects; D8/D9 recordings pending |
| M5 | Loop closure (FBoW + PnP + iSAM2 pose graph) | ✅ merged (PR #7); precision follow-ups open |
| M6 | Multi-session maps & relocalization | ✅ merged (PR #10); EuRoC MH_03–05 and D11/D12 pending |
| M7 | Lifelong mapping (persistence filters) | ✅ merged (PR #11); D13/D14 recordings pending |
| M8 | Voxel map & change detection | ✅ merged (PR #13); D13/D15 recordings pending |
| M9 | ROS 2 node & Nav2 integration | 🟡 node built, replay = offline runner (CI); live camera + robot (F1/F2) pending |
| M10 | Benchmarking, tuning, Jetson performance | ⬜ |
| M11 | Tutorial chapters per module | 🟡 chapters M1–M10 + reproduce walkthrough; exercises with solutions open |
| M12 | Long-term operation in changing spaces: height-band filter, exclusion zones | ⬜ |
| M13 | Ground-robot motion: wheel odometry, standstill, degenerate motion | ⬜ |
| v1.0 | [Definition of "solid"](#definition-of-solid-v10-release-criteria) met | ⬜ |

**Recommended order**:
M1 → M3 (synthetic) → M2 → M3 (EuRoC) → M3 (your data) → M5 → M4 → M6 → M7 → M8 → M12 → M9 → M13 → M10.
Start data collection (**D1–D4**) now, in parallel with M1. Calibration is the long pole for
running on your own camera.

## Handbook review — best practices still to integrate

We compared this roadmap with the *SLAM Handbook* (Carlone, Kim, Barfoot, Cremers, Dellaert,
eds., Cambridge University Press, compiled April 2026; *HB* below). The tasks it suggested are
folded into the milestones below and tagged **📖 HB §x.y, p.N** (book page numbers, not PDF
pages). Highest value first:

| # | Idea (HB) | Where | Effort |
|---|-----------|-------|--------|
| 1 | Pairwise consistency (PCM, max-clique) over loop / relocalization hypotheses (§3.2.2) | M5, M6 | M |
| 2 | Graduated non-convexity (GTSAM `GncOptimizer`) as the pose-graph safety net (§3.3.3–3.3.4) | M5 | M |
| 3 | Loop candidates gated by the back-end's pose uncertainty (Prelude I.3) | M5, M12 | S–M |
| 4 | Don't trust the odometry backbone blindly: soften edges over resets / weak tracking (Ch. 3, p. 96–98) | M5 | S |
| 5 | Wheel odometry, planar priors, slip gating (§12.4, §11.5) | **M13** (new) | L |
| 6 | Degenerate-motion detection (straight aisles) and honest covariance for Nav2 (§11.3.3) | M3, M9, M13 | M |
| 7 | Standstill: zero-velocity factors, information-based keyframes (§II.1.3, §7.4.1) | M3, M13 | S–M |
| 8 | Experience-based map growth and a memory budget by usefulness (§15.3.1) | M7 | M |
| 9 | Object-level change detection; gate change updates on localization quality (§15.3.2–15.3.3) | M8, M12 | S–M |
| 10 | Metrics beyond ATE: tracking %, relocalization %, repeatability, latency tails, memory, power (§18.8, §II.3) | M10, v1.0 | S–M |
| 11 | Calibration-health monitoring over weeks; time-offset check (§II.2.3, §11.4.2–11.4.3) | M9 | M |
| 12 | Faster dense integration: projective, hashed voxel blocks (§5.4.4) | M8, M10 | M–L |

**Cautions from the book** (and how the plan now handles them):
* *Hard removal by class* (`ignore_classes: [forklift, pallet]`) throws away useful static
  structure; removing only points whose label **conflicts with the map** works better (HB §16.3.1,
  p. 472). → M4 / M12 use masks as soft evidence; hard masks only for `person`.
* *A fixed loaded map with no re-optimization* bakes in wrong associations for weeks (HB §15.3.1.3,
  p. 435). → M7 map maintenance job.
* *Removing outliers greedily after a local least-squares solve* depends on the initial guess,
  and front-end checks are necessary but not sufficient (HB §3.3, p. 85–89). → M5 PCM + GNC. Stiff
  odometry should come from real covariances, not tuned constants.
* *Fixed-rate keyframes in a 2 s window* lose the motion information during long stops; iSAM2
  latency can spike (HB §7.4.1, p. 208; §11.4.1, p. 327). → M3 / M10.
* *EuRoC/TUM-VI never exercise ground-robot degeneracy* (HB Table 11.1, p. 326). M12's thinning
  of low features makes it worse. → M13 and D21.
* *Online extrinsic calibration under planar motion* can be ill-posed (HB p. 329) → monitor and
  alert; never update silently.

---

## TODO — possible without our own recordings (queued 2026-11-30)

Work that public data supports, not yet scheduled. In progress now: voxel submaps (M8), M12
height band + floor detection + exclusion zones, standstill handling (M3/M13), tutorial
chapters (M11).

- [ ] **More public data**: the rest of EuRoC (V1_01/03, V2_01–03: more laser-scanned rooms for
      voxel accuracy, more relocalization pairs) and TUM-VI corridor / magistrale (long,
      repetitive corridors, the closest public stand-in for aliased aisles, D10). Then
      **PCM / GNC** for wrong-place loops (M5)
- [ ] **OpenLORIS-Scene** (a ground robot with wheel odometry, people, revisits on different
      days; check license and format): start **M13 wheel-odometry fusion** and test lifelong
      mapping on robot motion
- [ ] **Odometry covariance consistency on real data**: share of VIO errors within 3σ on all 12
      sequences (as done for loops, M10); tune if over- or under-confident
- [ ] **Faster relocalization in dark / fast scenes** (MH_04/05: 7–8 s after the first mapped
      view); optional learned features that verify candidates only (needs onnxruntime) (M6)
- [ ] **Lifelong open items** (M7): room6's 1.47 % false prunes; a memory budget for the sparse
      map; adding views where lighting changes
- [ ] **Jetson-like profiling on x86**: CPU and memory per module, a 30 Hz budget at 848×480
      (M10)
- [ ] **Parameter sweeps with Pareto plots** on gpubox (`regression_report.py --set`): accuracy
      vs. time vs. memory (M10)

---

## M0 — Scaffolding, Docker, capture tool

**Build**
- [x] Multi-stage Dockerfile (base → orbbec driver → dev → builder → runtime)
- [x] `compose.yaml` services: build, test, shell, capture, foxglove
- [x] Entrypoint: USB access for Orbbec devices, drop to host uid
- [x] `turkey_core`: typed YAML config + validation, logging facade
- [x] `turkey_interfaces`: SaveMap / LoadMap / ResetMap
- [x] `turkey_ros`: component node stub (config + log bridge)
- [x] `turkey_capture`: rosbag recorder (MCAP/zstd) + live quality monitor
- [x] Theory chapters (`docs/theory/`) and `docs/REFERENCES.md`
- [x] CI workflow, devcontainer, clang-format, Apache-2.0

**Verify**
- [x] 11 C++ + 3 Python tests pass locally in Docker
- [x] Clean-clone reproduction of the CI command passes
- [x] CI green on GitHub (run 45876537420, after the `--no-build` fix)

**Exit**
- [x] PR #2 merged into `main`; PR #1 closed
- [ ] Delete the leftover branch `m0-scaffolding` on GitHub

**Loose ends (do opportunistically)**
- [ ] Build and smoke-test the `runtime` image target
- [ ] Build the arm64 image (Jetson) and run the tests on a Jetson
- [ ] Bump GitHub Actions to Node 24 versions (deprecation warning in CI)
- [x] Capture tool on the real camera (Gemini 335Lg, laser off): IR pair 30 Hz with 0 unmatched
      pairs, IMU ~200 Hz, depth; IR exposure options (`ir_brightness`, `ir_ae_max_exposure`,
      `ir_exposure`, `ir_gain`) verified to reach the camera (office: target 100 lifts the mean
      level 45 → 73, corners ×2)
- [ ] Capture tool: `laser_mode:=interleave` and that per-frame `metadata` topics identify
      laser-on frames
- [x] Replays isolated: `slam --bag` and `ros_replay_check.py` on a private ROS domain; the node
      drops stale (repeated / older) frames and IMU samples and warns on a second publisher
      (found on the first Gemini bag: a second publisher, most likely a concurrent replay, mixed
      in 345 extra frames; reproduced with two players)
- [x] Replays start only when connected: the player starts paused and the node resumes it once
      it sees every input topic; no input within `start_timeout_s` is an error, not a hang
      (3 of 21 replays had hung with the fixed 3 s start delay)

---

## M1 — Sensor models on proven libraries

*Library policy (see DEV_PLAN §2): GTSAM provides poses, Lie-group math and IMU preintegration;
OpenCV provides lens models and stereo rectification. Turkey writes only the adapters.*

**Build**
- [x] Docker image: GTSAM 4.2 (ROS-packaged) replaces Ceres
- [x] `makeImuParams()`: YAML noise model → GTSAM `PreintegrationCombinedParams` (z-up gravity)
- [x] `integrateImu()`: cut the IMU stream at frame times, interpolating boundary samples
- [x] `StereoRig`: OpenCV stereo rectification (radtan + fisheye) of feature *points*,
      rectified GTSAM `Cal3_S2Stereo`, body → rectified-left extrinsics, triangulation,
      whole-image rectification for debugging
- [x] Theory chapters 01–03: "In Turkey" sections point at the GTSAM/OpenCV classes used

**Verify**
- [x] GTSAM toolchain smoke test (containers of fixed-size types, incremental iSAM2)
- [x] IMU parameters: gravity direction and noise units
- [x] IMU prediction matches GTSAM's analytic `AcceleratingScenario` (off-grid frame times)
- [x] Midpoint integration is second order (error ÷ ~4 when the rate doubles)
- [x] Splitting an interval in two gives the same motion as integrating it whole
- [x] Predicted IMU covariance matches Monte-Carlo within ±25 % (validates noise units)
- [x] Rectification on the EuRoC calibration: matches row-aligned (< 5e-3 px), raw ↔ rectified
      round trip, triangulated points equal ground truth in the body frame
- [x] Same for a fisheye (equidistant) variant; nominal Gemini config gives 95 mm baseline

**Data**: none (synthetic + EuRoC calibration). Ideally **D1–D3** are recorded meanwhile.

**Exit**
- [x] All of the above green in CI

---

## M2 — Stereo front-end

*OpenCV does the image processing (Shi–Tomasi, pyramidal KLT, fundamental-matrix RANSAC,
CLAHE); Turkey's `FeatureTracker` is the policy around it.*

**Build**
- [x] Shi-Tomasi detection with min-distance spacing; existing tracks thinned longest-first
- [x] Pyramidal KLT tracking + forward–backward check
- [x] Gyro-aided prediction (pure-rotation homography as KLT's initial guess)
- [x] Fundamental-matrix RANSAC outlier rejection on rectified coordinates
- [x] Stereo matching left → right (KLT + rectified row check + positive disparity)
- [x] CLAHE option; external mask input; `dropTracks()` estimator feedback (for M4)
- [x] Debug visualization (`drawDebug`) and `run_frontend --video` on EuRoC-format data
- [x] EuRoC (ASL format) dataset reader (also used by M3)
- [ ] Affine KLT for patches stretched near the wide-FOV image edge (optional; see the gyro test)
- Moved to M9: laser-frame filter (needs the driver's per-frame metadata)

**Verify**
- [x] Synthetic: sub-pixel tracking accuracy (median < 0.05 px), stereo disparity and row
      error < 0.05 px
- [x] Gyro aid: an 11.5° whip-pan keeps ≥ 65 % of still-visible tracks (measured 71 %); without
      the gyro, 0
- [x] RANSAC rejects an independently rotating patch. Planar scenes / pure translation of a
      patch are degenerate for F (documented in the test); M4's IMU gating covers them
- [x] Masks, dropped tracks never resurrected, EuRoC reader on a synthetic dataset
- [ ] Runtime budget: ≤ 8 ms/frame at 848×480 on x86 (measure with `run_frontend` on real data)

**Data**: TUM-VI room1 (EuRoC optional — ETH's servers are very slow);
**D4** (`static_start`); **D5** (`loop`).

**Exit**
- [ ] ≥ 150 tracked features/frame on EuRoC MH_01 and on D5
- [ ] Median track length ≥ 15 frames on D5

---

## M3 — Sliding-window VIO

*GTSAM provides the optimization (fixed-lag iSAM2 smoother, IMU and stereo factors, robust
noise); Turkey's `VioEstimator` is the policy, and `VisualInertialOdometry` the wiring.*

**Build**
- [x] GTSAM `IncrementalFixedLagSmoother` over keyframes with `CombinedImuFactor`s, explicit
      landmarks with stereo (and mono fallback) factors, Huber robust noise
- [x] Landmark policy: created only after a second keyframe confirms the first stereo
      observation; refreshed timestamps keep seen landmarks in the window; weak (5 m) prior
      against cheirality-induced indeterminate systems
- [x] Prediction gating: observations far from the IMU-predicted projection are rejected and
      the track is dropped in the front-end
- [x] Keyframe selection: time interval or too few tracked landmarks
- [x] Initialization: static start (gravity → roll/pitch, gyro bias if really still, noise-aware
      motion check) or an explicit state
- [x] Failure recovery: reset from the IMU prediction (same world frame)
- [x] IMU-rate prediction (`VisualInertialOdometry::predict`)
- [x] `run_vio` offline runner (EuRoC/TUM-VI ASL format) → TUM trajectories
- [x] `tools/evaluate.py` (evo): SE(3)-aligned ATE, RPE per metre, plots, `metrics.json`
- [x] Bag replay for our MCAP recordings: `bag.launch.py` (deterministic, identical to `run_vio`;
      M9, `docs/ros.md`)
- [ ] Performance: keyframe solve is 28 ms median on TUM-VI, ~60 ms in the denser simulation;
      tune lag / keyframe rate / landmark count (M10)
- [x] Standstill handling: IMU + image detection with hysteresis → zero-velocity / no-motion
      factors, 1 keyframe/s while still, held pose (📖 HB §II.1.3, p. 187). Delayed
      marginalization (DM-VIO, §7.8.1) not done
- [x] Keyframes chosen by new information (median parallax ≥ 3 px, ≤ 0.3 s) rather than a fixed
      0.1 s interval: −31 % computation at equal accuracy (📖 HB §7.4.1, p. 208)
- [ ] Stereo-inertial initialization while moving (gravity, velocity, bias from the first
      keyframes) for restarts on a moving robot (📖 HB §11.1.2, p. 307; §7.3.7, p. 207)
- [ ] IMU fault handling: gaps and saturation → inflate noise or reset (📖 HB §11.5, p. 331)
- [ ] Observability monitor: marginal covariance of roll, pitch, yaw and accelerometer bias;
      flag degenerate motion (constant-velocity straight lines) (📖 HB §11.3.3, p. 325–326, Table 11.1)

**Verify**
- [x] Synthetic end-to-end (`test_vio_estimator`, 20 s / 20 m circle): final error 0.5 cm
      (0.02 % of path), yaw 0.2°, no resets
- [x] Static start: tilt error 0.05°, drift 0.5 cm in 3 s
- [x] 3 % gross outliers: 0 resets, final error 0.5 cm, 317 mismatches reported
- [x] Deterministic: two runs on the same data give identical trajectories
- [ ] Fixed-lag smoother vs. full batch solve on a short sequence (nice-to-have)
- [ ] Synthetic straight-line, constant-velocity run: the degeneracy flag rises, the estimate
      does not diverge (📖 HB Table 11.1)
- [ ] Consistency: Monte-Carlo NEES (pose, yaw) on synthetic data; first-estimate-Jacobian /
      yaw-gauge experiment if inconsistent (📖 HB §11.3, p. 320; §11.4.1, p. 328)

**Data**: TUM-VI room1–6 (downloaded; ETH's EuRoC servers proved too slow — EuRoC is optional);
**D1–D3** (calibration); **D4–D7**.

**Exit**
- [x] TUM-VI room1 runs to completion with no resets: ATE 7.2 cm over 146 m (0.05 %),
      RPE 1.9 cm per metre, 23 ms/frame median (see `docs/benchmarks.md`)
- [x] TUM-VI room1–6 all complete with no resets: mean ATE 9.1 cm, RPE 1.9 cm per metre
      (table in `docs/benchmarks.md`)
- [x] EuRoC MH_01 / MH_02 complete with no resets: ATE 6.5 / 4.3 cm
- [ ] Compare against published VIO-only results on the same sequences (cite the papers' tables)
- [ ] Real time: ≥ 30 Hz on x86 at 848×480 (p95 latency logged)
- [ ] D5 (your loop): end-point drift < 1 % of path length, VIO only
- [ ] D7 (fast motion): no divergence

---

## Regression testing — cross-cutting

- [x] `tools/regression_report.py`: runs every sequence in `tools/benchmarks.yaml`, writes a
      summary table (mean/median/max) + `summary.json`, compares with
      `tools/regression_baseline.json`, exits 1 on regressions (`docs/benchmarks.md`)
- [x] Initial baseline committed for TUM-VI rooms 1–6 and EuRoC MH_01/02
- [x] **Quick CI regression test** (60 s of the CI job, plus a 167 MB download (2 s) that is
      cached afterwards): runs the real pipeline end-to-end on a short, fixed clip and fails the
      build if accuracy regresses
  - [x] Clip: first 40 s of TUM-VI room1 (initialization, tracking, ~20 loop closures), cut by
        `tools/make_ci_clip.py` into a reproducible archive (8-bit, bit-identical to what the
        pipeline reads; TUM-VI is CC BY 4.0, attribution in the clip README)
  - [x] Clip + vocabulary hosted as release asset `ci-data-v2/turkey_ci_data.tar.gz` (v1 until the rename); SHA-256
        pinned in `ci.yml`, cached with `actions/cache` keyed by that checksum
  - [x] `ci_sequences` / `ci_tolerances` in `tools/benchmarks.yaml`; `regression_report.py --ci`
        with its own baseline `tools/regression_baseline_ci.json`; timing is not checked; a
        minimum loop count catches a silently disabled loop closer
  - [x] CI step after the unit tests; `report.md` + `summary.json` uploaded as a workflow artifact
  - [x] Determinism check: two runs must give byte-identical trajectories and loops
- [x] Cross-check the CI baseline against the GitHub runner's numbers (AMD EPYC runner = laptop to the mm). Re-baseline from a CI run
      if the CPU difference is larger than the tolerance
- [ ] Add our own Gemini 335Lg recordings to the registry as they arrive (D4–D18)

---

## Visualization (Foxglove) — cross-cutting

- [x] Foxglove SDK in the image (pinned, checksummed, x86-64 + aarch64)
- [x] `turkey_viz`: live WebSocket + MCAP recording of images, tracks, poses, TF, landmarks,
      frustum, per-frame stats and log messages (`docs/visualization.md`)
- [x] `run_vio --foxglove / --mcap / --rate`; layout `tools/foxglove/turkey_layout.json`
- [x] Loop-closure edges, pose graph, window factor graph and the map-frame trajectory (M5)
- [x] Voxel map and change regions (M8)
- [x] The ROS node's topics via foxglove_bridge (`foxglove:=true`), layout `tools/foxglove/turkey_ros_layout.json` (M9)

---

## M4 — Dynamic-object robustness

**Build**
- [x] Post-solve reprojection gating → flag dynamic tracks, and **remove the factors they already
      contributed** to the window (GTSAM `factorsToRemove`). This also improves clean data.
- [x] Confirmation delay for new landmarks (≥ 0.09 s), so a mover cannot enter the graph during a
      momentary standstill
- [x] Avalanche guard: a solve that would flag most of what is seen is distrusted
- [x] Dynamic "heat" grid with decay; blocks new detections (not tracks) in hot cells
- [x] Back-end → front-end feedback (drop flagged track ids)
- [x] External semantic-mask input: `addStereo(..., mask)` API and `run_vio --masks DIR`
- [x] External mask as a ROS topic (`mask` parameter of the node, M9)
- [ ] Optional ONNX segmentation plug-in (YOLO-seg class) behind a CMake flag. This is the remedy
      for slow movers (below); it needs onnxruntime in the image
- [ ] Masks as **soft** evidence: a class mask tightens the reprojection gate and lengthens the
      confirmation delay instead of deleting features (a parked forklift is good structure); only
      `person` is masked hard (📖 HB §15.2.1, p. 425–426; SuMa++ result §16.3.1, p. 472)
- [ ] Only if D9 fails: track one large rigid mover (constant-velocity factors) instead of just
      rejecting it; the book finds this pays off only beyond ~70 % occlusion (📖 HB §15.2.2, p. 426)

**Verify**
- [x] Synthetic: a moving cluster with 30 % of the features keeps ATE within 10 % of the static
      (oracle) case, with ≥ 90 % of its tracks neutralized. Measured: travelling with the camera
      1.00×; walking at 0.5 m/s 1.08×; 100 % neutralized. Without M4: 6.2 m and 73 cm.
- [x] Known limit, measured and tested: slow coherent movers (≤ 0.3 m/s, 30 % of the features)
      are followed by the estimate (theory ch. 07 §3.4). M4 does not make this worse.
- [x] Ablation script: `tools/dynamic_ablation.py` compares clean / M4 off / M4 on / oracle mask
      on real sequences with an injected object crossing the view (`run_vio --inject-dynamic`)
- [x] Clean-data check, averaged over 3 start frames × 8 sequences: VIO ATE 8.9 → 8.1 cm, SLAM
      2.5 → 2.4 cm (room1 VIO worse, 6.9 → 11.0 cm; its SLAM unchanged). Baselines updated
- [x] `regression_report.py --starts`: averaged runs, because single-run per-sequence VIO ATE is
      chaotic (±50 %) and misled two decisions

**Data**: **D8** (people walking), **D9** (large moving object filling the view).

**Exit**
- [ ] D8: ATE / end-point drift within 1.5× of the comparable static recording
- [ ] D9: no divergence while a large object crosses the view. Passed with the injected object on
      TUM-VI/EuRoC (M3: diverged); real recording pending

---

## M5 — Loop closure

*FBoW proposes places, OpenCV verifies them (ORB, PnP-RANSAC), GTSAM optimizes the pose graph
(iSAM2). Turkey's `LoopCloser` / `SlamSystem` are the policy and the glue.*

**Build**
- [x] Keyframe ORB extraction + stereo 3D points (sub-pixel: cornerSubPix + LK on the matched row)
- [x] FBoW in the image (pinned commit; ARM portability patch), behind a pluggable
      `PlaceRecognizer` interface with our inverted index
- [x] `train_vocabulary`; recipe: EuRoC MH_01+MH_02 → `data/vocabulary/turkey_orb_k10L5.fbow`
      (13 s), evaluated on TUM-VI (different places)
- [x] Normalized BoW score, recent-past exclusion, temporal-consistency check
- [x] Geometric verification: ratio-tested matching + EPnP-RANSAC + LM refinement, ≥ 80 inliers
- [x] GTSAM iSAM2 pose graph (Gaussian loop edges — see theory ch. 08) in its own thread
      (inline offline); drift correction `T_map_odom`; `SlamSystem` (REP-105 frames)
- [x] `run_vio` writes map-frame trajectories and `loops.txt`; `tools/analyze_loops.py` audits
      every loop against ground truth; `tools/regression_report.py` compares VIO vs. SLAM and checks for regressions
- [x] Foxglove: pose graph `/slam/graph` (odometry edges, magenta loop closures), corrected path
      `/slam/path`, window factor graph `/vio/factors` (IMU + visual factors), factor counts
- [ ] **PCM** (no wrong-place loops on the benchmarks yet; all "wrong" ones were imprecise, now
      handled by the covariance + σ cap; needed for D10 aliasing): buffer verified loop hypotheses, test them pairwise (cycle loop–odometry–loop–
      odometry against identity, χ² threshold growing with the odometry between them), accept the
      maximum clique; require a clique ≥ 3 in aliased maps (📖 HB §3.2.2, p. 81–85)
- [ ] **GNC** back-end: background batch `GncOptimizer<LM>` (truncated least squares, odometry
      edges as known inliers) after each loop batch, re-seed iSAM2; ablate against the current
      χ² removal on room1/4/6, MH_01 and D10 (📖 HB §3.3.3–3.3.4, p. 89–97; PCM + GNC best, p. 98)
- [ ] Spatial gating: when localized, only keyframes inside the predicted pose's 3σ region are
      loop candidates; anything outside needs a PCM clique (📖 HB Prelude I.3, p. 10)
- [ ] Odometry edges that span a VIO reset or a weak-tracking interval get inflated covariance
      and are not "known inliers" (📖 HB p. 96–98; Ch. 6 §6.3, p. 180)
- [x] Loop-edge covariance from the PnP Jacobians (with stereo depth uncertainty per point and
      a fitted 2 %-of-length term), carried to the body frame with the adjoint; loops with σ > 4 cm
      not used. Checked against ground truth (median |e|/σ 1.53); loops > 0.2 m off 1.7 → 0.7
      (📖 HB §6.2.1, p. 175; §2.1.4–2.1.5, p. 59–61)
- [ ] After a correction > 10 cm, iterate iSAM2 until converged (or batch LM and re-seed); log
      iterations and final error (📖 HB §1.7.3, p. 50–51)
- [ ] Verification: OpenCV USAC (MAGSAC++ / PROSAC ordered by ratio score) and a 3D–3D
      distance-invariant clique pre-filter before PnP (📖 HB §3.4, p. 98; Example 3.2, p. 82)
- [x] 4-DoF behaviour in the 6-DoF graph: GTSAM `Pose3AttitudeFactor` per keyframe; the tilt was
      real (MH_02 4-DoF SLAM ATE 10.3 → 3.8 cm); theory ch. 08 §6.2a

**Verify**
- [x] BoW: the right place wins (unit test)
- [x] Verification recovers a known relative pose to 2 mm / 0.04° and rejects another place
- [x] Pose graph removes injected drift on a synthetic loop (0.77 m → 0.05 m)
- [x] Precision: 0 wrong loops on TUM-VI room2 (152 loops audited vs. ground truth)
- [x] Post-optimization consistency check (chi²) with a stiff pose graph removes imprecise loops
- [ ] Precision on all benchmark sequences: a few imprecise loops (0.2–0.4 m, right place) still
      pass on room1/room4/room6/MH_01. Next ideas: weight loop edges by the PnP inlier geometry
      (covariance from the inlier spread / depth), reject loops dominated by distant points,
      bidirectional verification
- [ ] Tune loop-edge sigma to the measured loop accuracy (median ~2 cm / 0.6° vs. the current
      5 cm / 1.1°) so single loops pull harder against the stiff odometry chain; re-baseline
- [ ] Tracking latency while the pose graph runs (live, `--async`): p95 logged

**Data**: TUM-VI rooms, EuRoC MH_01/02; later **D5**, **D6** (figure-8), **D10** (perceptual
aliasing: repetitive corridors/aisles).

**Exit**
- [x] TUM-VI room2: ATE 18.3 cm (VIO) → 2.0 cm (SLAM, final pose graph)
- [ ] Full-system ATE ≤ VIO-only ATE on every benchmark sequence
- [ ] D5 / D6: end-point error after loop closure < 0.2 % of path length
- [ ] D10: no false loops accepted (precision = 100 %)

---

## M6 — Multi-session maps & relocalization

**Build**
- [x] Map serialization (`turkey/map/keyframe_map.hpp`): keyframes (session, time, pose,
      keypoints, ORB descriptors, stereo 3D points), pose-graph edges with noise, sessions,
      camera and vocabulary metadata; versioned (v1); OpenCV FileStorage, gzip + base64
- [ ] Persistence state per map point in the file (with M7)
- [x] Load map as a fixed prior (`mapping.fix_loaded_map`, default) or refinable; relocalize by two
      agreeing verified matches; `map → odom` valid only once relocalized (`Output::localized`)
- [x] Session joins the map's pose graph at relocalization, inserted already in the map frame
      (theory ch. 08 §7)
- [x] Sequence handling: *not needed within a run*. The VIO restarts in the same odom frame after
      a failure (ch. 06), so tracking loss leaves drift for loop closure, not a new frame. New
      frames come from sessions, which merge on relocalization.
- [x] `SlamSystem::saveMap / loadMap`, `run_vio --save-map / --load-map`
- [x] `save_map` / `load_map` / `reset` ROS services (M9; save → load → relocalize tested live)
- [x] `turkey_map_view`: a saved map in Foxglove without camera, bag or ROS (MCAP or WebSocket):
      voxels, grid, one coloured path per session, loop edges, map points by persistence
      (`tools/foxglove/turkey_map_layout.json`, docs/visualization.md)
- [x] **Localization-only mode** (`mapping.localization_only` / node parameter): the loaded map
      is frozen. No new keyframes join the map or pose graph; no voxel integration, persistence
      updates or map-point changes; no ORB description beyond what relocalization and map-relative
      loop closures need. The pose comes from VIO + matches against the stored keyframes only.
      Cheaper than mapping (loop closer ~150 ms / keyframe on the laptop today), and the map
      cannot be corrupted by a bad session. Measure relocalization rate, pose error vs. the
      mapping mode, and CPU on office loops / EuRoC pairs; `save_map` refuses (nothing changes).
      Foxglove: show the frozen map and the matched keyframes.
      Done (PR #36): EuRoC / TUM-VI pairs give the same pose error as mapping mode with a third
      less loop-closer work; loops within the session stay (drift outside the map);
      `~/status.localization_only`, map matches as loop edges (docs/ros.md, performance.md).
- [ ] Keyframe culling / map size management (maps are ~50–90 MB per sequence today, M7)
- [ ] Relocalization agreement tolerance grows with the odometry between the two matches
      (now fixed 0.3 m / 3°), or relocalization uses the PCM clique from M5 (📖 HB p. 83, fn. 9)
- [ ] Optional learned features (ONNX SuperPoint + LightGlue) that verify only relocalization and
      loop candidates, not every frame; measure on MH_04/05, low-light D5 and Jetson (📖 HB §13.2,
      p. 374–375; §15.3.1.2, p. 434; §7.3.6, p. 207)

**Verify**
- [x] Save → load round-trip is bit-exact (`test_keyframe_map`)
- [x] Synthetic: a second session with an unknown offset (69° yaw, 6 m) relocalizes at its 3rd
      keyframe and recovers the offset to 1.5 mm / 0.02°; merged map has both sessions
- [x] `tools/relocalization_report.py`: time to relocalize and cross-session consistency (session 2
      through session 1's ground-truth alignment, no re-alignment) on EuRoC + TUM-VI pairs,
      including mid-sequence starts (`docs/benchmarks.md`)

**Data**: EuRoC MH_01 → MH_02–05; **D11** (two sessions, same place, different days);
**D12** (kidnapped robot: cover the lens mid-run).

**Exit**
- [ ] Relocalization succeeds within 5 s on MH_02–05 against an MH_01 map. MH_02 1.1 s, MH_03
      3.9 s ✅; MH_04 / MH_05 34 / 32 s ❌. They face views MH_01 never saw for their first 25 s,
      and need 8 / 7 s after the first mapped view (`docs/benchmarks.md`). In a chained map
      (MH_01–03): 5.7 s. TUM-VI room1 → rooms 2–6: 1.1–2.6 s, 2.0–2.9 cm
- [ ] Faster relocalization in dark / fast scenes (MH_04/05: 7–8 s after the first mapped view)
- [ ] D11: second session relocalizes and merges; consistency error < 5 cm at revisited markers
- [ ] D12: recovers from the lens cover and re-merges without manual action

---

## M7 — Lifelong mapping (persistence filters)

**Build**
- [x] Persistence filter (log-space recursion, exponential survival prior, per-observation
      likelihoods), `turkey/mapping/persistence_filter.hpp`
- [x] Visibility test, dense stereo depth (OpenCV SGBM): occluded / seen through / surface present;
      guided ORB re-detection (`turkey/mapping/persistence_observer.hpp`)
- [x] Only observe ≤ 10 s after a verified loop/relocalization, ≤ 1 update per point per 2 s, an
      observation step at most every 0.5 s
- [x] Pruning of low-persistence points (unused by verification, dropped on save); stale keyframes
      leave place recognition
- [x] New keyframe insertion over changed areas (`changed`, never culled, saved); culling of
      redundant unchanged views on save
- [x] Map file v2: filter state, keypoint orientation/octave, stale/changed flags; per-session
      statistics (points added / pruned, keyframes culled); v1 still loads
- [x] `tools/lifelong_report.py`: session chains (relocalization, consistency, map size, false
      prunes)
- [ ] Investigate room6's 1.47 % false prunes (vs. ≤ 0.14 % elsewhere)
- [ ] Use the camera's own depth stream when available (Gemini 335Lg) instead of SGBM
- [ ] **Experience-based growth**: add keyframes where a mapped area relocalizes weakly (few PnP
      inliers, slow) even without geometric change, e.g. lighting; link sessions that do not
      match directly through one that matches both (📖 HB §15.3.1.1, p. 433)
- [ ] **Memory budget**: count how often each map point is a verification inlier; keep the most
      useful N per area under `map.max_mb`; report in `lifelong_report.py` (📖 HB §15.3.1.3, p. 434)
- [ ] Information-aware culling of keyframes and edges (weighted spanning-tree / D-optimality
      measure) and a per-map health report (algebraic connectivity, weakly connected aisles to
      revisit) (📖 HB §6.2.2, p. 178; §6.3, p. 181)
- [ ] Persistence updates only while localization is good (inlier count, covariance); log the
      suppressed updates. A pose error looks exactly like a change (📖 HB §15.3.3, p. 442)
- [ ] Offline cleaning on `saveMap`: once poses are final, check each map point against all
      later views for visibility consistency (📖 HB §15.3.2.1, p. 435–436)
- [ ] **Map maintenance job** (nightly, offline): robust (GNC) multi-session bundle adjustment,
      re-check of loop edges, then summarize; `map_doctor` re-solves the saved pose graph from a
      global initialization (Shonan / chordal) and flags maps that disagree (📖 HB §15.3.1.3,
      p. 435; Ch. 6 §6.1, p. 150)

**Verify**
- [x] Filter posterior equals the closed form (theory ch. 09) for random observation sequences
      (500 sequences, max error 1e-14) and reproduces the §3.3 tables
- [x] Synthetic: removed object's points ≥ 85 % gone within 3 revisits (measured 89 %; the rest
      lie where stereo has no depth); static points survive 99.8 %
- [x] Occlusion (a person standing in front) does not prune the occluded points (1560 occluded,
      0 lost)
- [x] Real data (static TUM-VI rooms, 6 chained sessions; EuRoC MH_01→02): false prunes
      0.01–1.47 % per session, relocalization 1.1–1.3 s, cross-session error 1.9–3.4 cm;
      single-session accuracy unchanged

**Data**: **D13** (before/after pairs with documented changes); **D14** (multi-week series).

**Exit**
- [ ] D13: ≥ 90 % of points on removed objects pruned after the after-change session; < 2 %
      of static points pruned (static part on benchmark data: max 1.47 %)
- [ ] D14: relocalization success ≥ 95 % across all sessions; map size stays bounded

---

## M8 — Voxel map & change detection

**Build**
- [x] OctoMap (Ubuntu `liboctomap-dev`) occupancy with clamped log-odds, fed with keyframe depth
      (stereo SGBM, shared with M7), discrete ray casting, free space cleared up to 2 voxels short
      of each surface
- [x] Hysteresis + dwell state machine → appeared / disappeared events, with a neighbourhood test
      (a surface moved by < 15 cm has not changed)
- [x] 2D occupancy grid projection (height band above an estimated floor surface) for Nav2,
      written in map_server format (`grid.pgm` / `.yaml`)
- [x] Rebuild from stored keyframe clouds after large loop corrections (> 10 cm / 2°)
- [x] Voxel map saved / loaded with the keyframe map → changes detected across sessions
- [x] Foxglove: `/map/voxels`, `/map/grid`, `/map/changes`, `/map/points` (M7 persistence),
      `/map/stats`, a top-down **Map** panel and a **Map** plot; `tools/render_map.py` pictures
- [ ] Depth source selection: laser-on depth in interleave mode, passive otherwise (with the
      Gemini node, M9)
- [x] Faster, bounded integration (M10): change state only for changing voxels, one octree
      descent per voxel, periodic pruning, sorted key vectors, sector-parallel rays, no change
      tracking in rebuilds. MH_04: 1.9 → 1.1 GB, rebuild 35 → 9 s (theory ch. 10 §8.1)
- [ ] Integration ≤ 15 ms in large halls (now 26–71 ms median): hashed projective integration
      (below) or submaps
- [ ] Grazing-angle stripes in the grid along distant walls
- [ ] **Object-level changes**: cluster appeared/disappeared voxels into objects; one persistence
      state per cluster; prune the cluster's map points together (no "half pallets") (📖 HB
      §15.3.2.2–15.3.2.3, p. 438–439; §15.3.3, p. 442)
- [ ] Change detection paused while localization is weak (shared gate with M7) (📖 HB §15.3.3, p. 442)
- [ ] Mask M4-flagged tracks and segmentation masks out of the depth **before** voxel
      integration and persistence observation, so a standing worker is not an "appeared"
      object (📖 HB §5.5.1, p. 146)
- [ ] Range-dependent sensor model: stereo depth error grows with z², so hit/miss weights fall
      with distance (📖 HB §7.7, p. 218–219)
- [ ] Benchmark a projective integrator on hashed voxel blocks (Bonxai / OpenVDB / wavemap)
      against OctoMap on D13 depth, keeping clamped log-odds and the change state machine
      (📖 HB §5.4.4.3–5.4.4.4, p. 139–141)
- [x] Rebuilds without stalls: sliced over keyframes, swap when caught up (MH_04 worst frame
      23.6 → 2.1 s; theory ch. 10 §8.2)
- [ ] Keyframe-anchored voxel submaps (📖 HB §5.5.2, p. 147): for unloading distant parts of very
      large sites; needs change detection across submaps

**Colour 3D maps (RGB + depth, optional)**
- [ ] **RGB and depth capture as an option**: `capture.launch.py` / `gemini_335lg.launch.py`
      arguments (`color:=true`, `depth:=true`, resolution and rate) that record the Gemini's
      colour stream and its hardware depth (+ `camera_info` and the colour/depth extrinsics from
      the camera's TF) next to IR + IMU. Off by default (bag size, USB bandwidth, CPU); check
      that IR + IMU timing and the dropped-frame count do not suffer with them on. The node
      accepts but does not need them; SLAM keeps running on IR stereo.
- [ ] **Colour map builder** (`turkey_color_map`, offline): from a saved map's **loop-corrected
      keyframe poses** plus the recording, fuse depth (hardware depth, or SGBM from IR stereo)
      with colour (RGB, or the IR image as grey when there is no colour) into a coloured 3D map:
      TSDF fusion on an established library (Open3D `ScalableTSDFVolume`, or nvblox on the
      Jetson) → coloured point cloud and mesh (PLY). Colour frames are not synchronized with the
      IR keyframes: interpolate the pose at each colour timestamp (keyframes + VIO poses), apply
      `T_body_color`, skip frames with fast rotation (motion blur)
- [ ] Foxglove: the coloured cloud / mesh in `turkey_map_view` (`/map/color_cloud`) and a
      lower-resolution live preview from the node; layout + docs
- [ ] Verify: colour-to-geometry alignment on an office loop (edges of doors, posters within
      ~1–2 voxels), colour/depth extrinsics and time offset checked (or estimated), build time
      and size for the big office map; compare hardware vs SGBM depth

**Verify**
- [x] Synthetic: inserted then removed box → appeared then disappeared events (190 / 148, **0
      elsewhere**); a passer-by gives none; grid matches voxels (`test_voxel_map`)
- [x] OctoMap clamping lets a saturated voxel flip back within 6 free observations
- [ ] Integration ≤ 15 ms per keyframe on x86: **50–70 ms** per 25 k-point scan (gpubox),
      130 ms (laptop), at ≤ 2 scans/s in the loop-closure thread
- [x] Real data: 92 % of voxels within 10 cm of EuRoC V1_02's laser scan (median 4 cm); false
      change regions in static scenes 0 / 2.7 per 100 m² (object-sized: 0 / 0), down from
      598 / 295 without the neighbourhood test

**Data**: **D13**, **D15** (objects moved while the camera watches).

**Exit**
- [ ] D13: ≥ 80 % of documented changes are detected as change regions, with ≤ 1 false change
      region per 100 m² (static part on benchmark data: TUM-VI 0, Machine Hall 2.7 strict / 0
      object-sized)
- [x] 2D grid accepted by Nav2: `nav2_map_server` loads the node's `grid.yaml`, and `/map` is
      latched like map_server's (`tools/ros_replay_check.py`, every CI run). Costmap on the robot: F2

---

## M12 — Long-term operation in changing spaces (people, pallets)

**Scenario.** The robot localizes for weeks against a **pre-stored map** (M6) in a space with
many moving people and with piles of objects (pallets, boxes, carts) that appear and disappear
day to day. Localization must rest on what is permanent: walls, columns, racking structure,
ceilings, high signage. Two features, both configurable per site and both cutting map points
out *before* they can produce wrong matches. They sit alongside the M7 persistence filter, which
only learns that something is gone after it has already been seen missing.

Builds on: M4 (dynamic tracks), M6 (stored map, relocalization), M7 (persistence), M8 (voxel
map and change regions). Ships after M8; feature A's front-end part can land with M4.

### Feature A — Ignore moving objects and everything below a height band

Default band: **keep only points ≥ 1.83 m (6 ft) above the floor**; configurable, e.g.
`map_filter.min_height_m`. People, carts, forklifts and pallet stacks live below it.

**Build**
- [ ] Floor reference in the map frame: gravity from the VIO (z is already gravity-aligned) plus
      the floor height, from the robot's `base_link` (M9: camera mount height) or from a floor-plane
      fit (RANSAC on low stereo points) when running hand-held
- [ ] Height filter on **map points**, used for the stored map, relocalization and loop
      closure: points below the band are not stored as map landmarks, and their ORB features are
      left out of the BoW descriptor and PnP verification
- [ ] Separate, softer setting for **odometry** (VIO). Short-term tracking still benefits from
      static low features, so by default these are only down-weighted, not removed. Removing
      them all would starve a forward-looking camera mounted below 1.8 m (see the risk below)
- [ ] **Moving objects** at any height: M4 machinery (post-solve reprojection/epipolar gating,
      dynamic heat grid, optional person/forklift segmentation masks) also keeps flagged tracks
      out of the map
- [ ] Optional height-band and semantic class lists: `ignore_classes: [person, forklift, pallet]`,
      applied to the **stored map** only, and only where the class conflicts with the map; the
      odometry uses masks as soft evidence (M4) (📖 HB §16.3.1, p. 472)
- [ ] Foxglove: map points coloured kept / below band / dynamic; the band drawn as a plane

**Verify**
- [ ] Synthetic: random points with known heights → exact split at the threshold, under
      arbitrary camera tilt (gravity from the estimator, not from the camera axis)
- [ ] Floor-plane fit: < 2 cm height error on synthetic stereo with 30 % clutter
- [ ] Ablation on D19: relocalization and ATE with the filter on vs. off (auto-generated table)

**Risk / camera mounting.** A camera at ~1 m looking straight ahead sees few points above 1.8 m
in a low-ceiling room. Check the keep ratio per keyframe on D19 early. If it is too low, tilt the
camera up 10–20° or lower the band. Relocalization reports "too few permanent features" instead
of guessing.

### Feature B — Exclusion zones: ignore parts of the map with large object changes

**Build**
- [ ] Zone file per map (`zones.yaml`, stored and versioned with the map): named 2D polygons in
      the map frame with an optional height range, e.g. `pallet_staging`, `loading_dock`.
      Points inside a zone are never used for localization or loop closure and never enter the
      persistent map; change detection there is reported as "expected" rather than as an anomaly
- [ ] **Finding the zones (data-driven):** M7/M8 statistics over sessions → a per-cell
      *change-frequency* heat map (appeared/disappeared events and pruned points per m² per
      session). Cells above a threshold are proposed as zones; a person approves or edits them
- [ ] Zone editing without code: draw in Foxglove (map + heat map shown) or edit the YAML; a
      `zones` CLI `propose` / `apply` / `show`
- [ ] ROS 2: zones loaded with the map, reloadable at runtime (service), published as markers
- [ ] Interaction with A: zones are absolute (all heights) unless a height range is given;
      above-band points inside a zone, e.g. ceiling over a dock, can stay usable
- [ ] Per-object change counts (M8 object clusters) feed the zone proposals
- [ ] Time-dependent zones: change heat map split by hour / weekday (docks and staging change
      with shifts, FreMEn-style); export a people-flow layer for the Nav2 costmap (📖 HB §15.3.4,
      p. 445)
- [ ] Offline labelling aid only: foundation models (SAM-class masks, MASt3R / VGGT) to label
      pallet areas in D20 as zone ground truth (📖 HB §17.2.3, p. 499; §13.6, p. 394)
- [ ] Later (L): a light aisle / region layer (3D-scene-graph style) over the 2D grid to name
      zones and check loop candidates in repetitive aisles (📖 HB §16.4, p. 483–487)

**Verify**
- [ ] Unit: point-in-polygon with height range, incl. concave polygons and zone edges
- [ ] Synthetic multi-session: a region whose boxes are shuffled every session is proposed as a
      zone after ≤ 3 sessions; static regions are never proposed
- [ ] Relocalization in D20 with zones on vs. off: fewer wrong or rejected matches, same or
      better success rate

**Data**: **D19**, **D20** (below).

**Exit (A + B together)**
- [ ] D19/D20: relocalization success ≥ 95 % across all sessions, **zero** wrong relocalizations
      or loops, ATE vs. a static-day session within 1.5×
- [ ] Map points kept in zones or below the band: 0 (by construction; checked by a test)
- [ ] Proposed zones cover ≥ 80 % of the documented pallet areas in D20 with ≤ 20 % false area

---

## M9 — ROS 2 node & Nav2

**Build**
- [x] Synced IR pair, IMU and optional mask subscriptions; callbacks only enqueue, one worker
      thread owns the SLAM and feeds it exactly as `run_vio` does (`docs/ros.md` §4)
- [ ] Depth subscription (the camera's own depth for M7/M8 instead of SGBM)
- [x] Laser-frame filtering from driver metadata (`frame_laser_power`, from the driver source):
      laser-on frames skipped in interleave mode
- [ ] Visual check: zero tracks on laser dots in an interleave recording (needs the recording)
- [x] Odometry at the IMU rate (199 Hz, preintegrated from the latest keyframe), TF
      `map → odom → base_link`, pose, path, landmarks, voxels, changes, grid (latched), pose
      graph, `~/status` (health, timing, latency, backlog)
- [x] Calibration from `camera_info` + TF, or YAML (`calibration` switch; equal to 6.5e-13)
- [x] `base_link → IMU` from the robot's URDF/TF (camera mount arguments in the Gemini launch)
- [x] Services `~/save_map`, `~/load_map`, `~/reset` (run between frames in the worker)
- [x] Launch: `gemini_335lg.launch.py` (driver + Turkey), `bag.launch.py` (replay),
      `turkey.launch.py` (node only)
- [x] Foxglove layout `tools/foxglove/turkey_ros_layout.json` (RViz is not in the image;
      Foxglove covers it)
- [x] `slam` compose service (camera → SLAM live, or `--bag`)
- [x] `tools/asl_to_bag.py`: any EuRoC / TUM-VI sequence as a Gemini-layout bag
- [x] Found and fixed on the way: relocalization logged through a dangling pointer (M6)
- [x] Honest `Odometry` covariance (the smoother's marginals, off the tracking thread, propagated
      to IMU rate) on `/odom` and `~/status` (σ position / yaw / tilt) (📖 HB §11.3.3, p. 325–326)
- [ ] Degeneracy flag on `~/status` (M3 observability monitor)
- [x] Found on the way: world-frame landmark priors gave the VIO fake yaw/position information
      (covariance overconfident); now relative to the first keyframe (theory ch. 06 §6.1)
- [ ] Calibration-health monitor: trend of the stereo rectified-row residual and a windowed
      camera–IMU extrinsic estimate with a strong prior, enabled only under enough excitation;
      alerts, never updates silently (📖 HB §II.2.3, p. 190–191; §11.4.2, p. 329)
- [ ] Time offset: check Kalibr's t_d on D2 and again through the ROS pipeline (USB / driver
      stamps); optional online t_d estimation (📖 HB §11.4.3, p. 329–330)

**Verify**
- [x] Replay test (`tools/ros_replay_check.py`, in CI): node starts, consumes the CI bag,
      publishes all topics; results byte-identical to `run_vio`
- [x] TF tree check: `map → odom → base_link` present, one parent per frame
- [x] Message rates and latency measured (live mode: `/odom` 199 Hz, latency p50 17 ms / p95
      47 ms on gpubox)
- [x] Unit tests of the ROS conversions (`test_conversions`, 7 tests)
- [ ] Same on the Jetson (M10)

**Data**: any D-series bag replayed; then live (**F1**, **F2**).

**Exit**
- [x] Bag replay output identical to the offline runner (all six result files, every CI run)
- [ ] Live with the camera (**F1**)
- [ ] Nav2 navigates a goal sequence on the robot using Turkey's map and TF (**F2**)

---

## M10 — Benchmarking, tuning, performance

**Build**
- [ ] One-command benchmark: `docker compose run --rm bench` → `docs/benchmarks.md` table
- [ ] Parameter sweeps (features, window size, noise inflation) with recorded results
- [ ] Profiling (perf / tracing) on x86 and Jetson Orin
  - Every step, its effect and its accuracy check: [performance.md](performance.md)
  - [x] Per-stage timing in the ROS node (`frame_timing.csv`, `keyframe_timing.csv`,
        `node_stats.json` → `timing_ms`; `docs/ros.md` §4): office2 on the laptop and gpubox
  - [x] Map publishing off the worker thread (it waited for the voxel lock); Gemini config
        `keyframe_interval_s: 0.2` (laptop live office2: 31 % → 2.5 % frames dropped)
  - [x] Cheaper detection: Shi–Tomasi response in cache-sized strips (same corners) and, in the
        Gemini config, on the half-resolution level (laptop: 10.7 → 2.6 ms / frame)
  - [x] Pipeline the estimator with the front end (`estimator.pipelined`, Gemini config):
        feedback one frame late, still deterministic; laptop live worker 16.9 → 14.5 ms / frame
  - [x] Compiler flags (`tools/compiler_variants.sh`): `-O2` / `-O3` / LTO equal; GTSAM + Turkey
        at `x86-64-v3` smoother −10 %, run −1 % → not adopted; Turkey alone with `-march` vs. apt
        GTSAM crashes. Revisit for Jetson (performance.md §6)
  - [x] Map keyframes and voxel scans by motion, not time (`loop_closure.map_keyframe_*`,
        `mapping.voxel_min_*`; odometry-edge sigmas × √span). Gemini config: 0.15 m / 10° and
        1 m / 20°; datasets: map keyframes −49 %, wall −33 %, final ATE +7 %; voxel scans −38 %,
        completeness −1.2 pt (performance.md §7)
  - [ ] Deterministic asynchronous loop closure, so replays approach live speed (inline loop
        closure is ~300 ms per keyframe on the laptop)
  - [ ] Track down the rare run-to-run difference under parallel load (1 of 36 sweep runs)
- [ ] Regression guard in CI: see "Regression testing" (quick CI regression test)
- [ ] Metrics beyond ATE in `regression_report.py` (📖 HB §18.8, p. 545–547; §II.3, p. 191–192;
      `tools/metrics.py`, results in `docs/benchmarks.md`):
  - [x] tracking-time %, time to first estimate
  - [ ] relocalization success %, pose repeatability at markers across sessions
  - [x] p99 / max frame time; peak memory and memory growth per minute
  - [ ] Jetson power
  - [x] 4-DoF-aligned ATE, RPE at 1 / 5 / 10 m in % and °/m
  - [x] loop precision, recall vs. ground-truth revisits, revisits found, F1, loop error
  - [ ] place recognition PR curve / AUC over candidates (needs rejected candidates logged);
        map MB per m²
  - [x] report every sequence, including failures (failed runs are rows)
  - [ ] Pareto plots for the parameter sweeps
- [ ] **Found by the new metrics**: voxel rebuild stalls (now 35 → 9 s; submaps for the rest);
      memory growth (MH_04 871 → 314 MB/min); 6-DoF pose graph tilts MH_02 (fixed with attitude
      factors); returns to a place without any loop on 4 of 12 sequences
- [ ] Latency control: cap iSAM2 relinearization / iterations; thread priorities so mapping and
      voxels never starve tracking (📖 HB §11.4.1, p. 327; §7.2.4, p. 197)
- [ ] IMU intrinsic model (scale / misalignment, Kalibr) on D2; compare ATE (📖 HB §11.1.1, p. 306)
- [ ] Log exposure / gain; slow or locked auto-exposure; affine-brightness KLT option if lighting
      changes hurt tracking (📖 HB §7.3.1.2, p. 199–200)

**Verify / Exit**
- [ ] Benchmarks table: EuRoC, TUM-VI (subset), your D-series, next to published baselines
- [ ] Real time on Jetson Orin at 848×480 @ 30 Hz (≤ 33 ms p95 end-to-end)
- [ ] CPU and memory budget documented for a 1-hour run

---

## M11 — Tutorial chapters (per module)

- [x] Theory chapters 01–11 + references
- [x] Per-module tutorial chapters linking theory → code → experiments (`docs/tutorial/`, M1–M10)
- [x] "Reproduce our results" walkthrough (`docs/tutorial/00_reproduce.md`; a D-series bag once recorded)
- [ ] Exercises with solutions branch

---

## M13 — Ground-robot motion (wheel odometry, standstill, degeneracy)

*Added from the SLAM Handbook review. Handheld and drone benchmarks never show what a warehouse
robot does all day: drive straight down aisles at constant speed, stop for minutes, and lose
vision when a forklift passes. Straight constant-velocity motion makes roll/pitch
indistinguishable from accelerometer bias (📖 HB §11.3.3, Table 11.1).*

**Build**
- [ ] Subscribe to the robot's wheel odometry (`nav_msgs/Odometry` or joint states);
      preintegrate the body velocity between keyframes into a relative-pose factor with a
      propagated covariance (📖 HB §12.4.2.2, p. 352)
- [ ] Soft planar-motion / no-lateral-slip prior, switchable per robot (📖 HB §11.5, p. 331)
- [ ] Slip and fault gating: χ² test of the wheel factor against vision + IMU; only add it when
      the sensor is healthy; robust cost (📖 HB §12.4.3, p. 353; §12.5.2, p. 354–355)
- [ ] Fallback: wheel + IMU dead reckoning while vision is lost, with the uncertainty growing
      honestly
- [ ] Wheel ↔ IMU extrinsics and wheel scale from the M3 calibration data or online with a strong
      prior
- [ ] Foxglove: wheel-only vs. fused path, slip flags, degeneracy flag

**Verify**
- [ ] Synthetic straight-aisle run with constant speed: with wheel factors the attitude/bias
      ambiguity is resolved; without, the degeneracy flag rises
- [ ] Synthetic slip (wheels spinning, robot still) is rejected by the gate
- [x] Standstill with a passer-by (synthetic, 15 s): drift 9.7 → 1.9 cm, 0 false standstills
      while moving (`test_vio_estimator`)
- [ ] Standstill for 5 min on the robot (D21)

**Data**: **D21** (below), **D18**.

**Exit**
- [ ] D21: drift < 1 % of distance with vision; with a 10 s vision blackout, < 0.5 m error
- [ ] No regressions on the handheld benchmarks with wheel odometry disabled

---

## Real-world data collection

All recordings use `docker compose run --rm capture session:=<place> scenario:=<id>`. See
[hardware/capture_guide.md](hardware/capture_guide.md) for how. Keep every bag's
`.capture.yaml`; it should show no warnings, `stereo.unmatched: 0` and `static_start_complete: true`.

**Ground truth without a motion-capture system**: put tape **markers** on the floor at the
start/end point and a few waypoints, and measure distances between them with a tape or laser
measure. Returning precisely to a marker gives a free end-point error. Optionally, print a few
large AprilTags at surveyed positions; they give point checks along the path.

### Calibration (needed before M3 on your camera)
- [ ] **D1** `calib_camera`: AprilGrid, stereo intrinsics/extrinsics → Kalibr *(print a 6×6 grid)*
- [ ] **D2** `calib_imu`: AprilGrid with full 6-axis excitation at `imu_rate:=500hz` → Kalibr
      camera–IMU extrinsics and time offset
- [ ] **D3** `imu_static`: 2–3 h untouched, `fps:=5 record_depth:=false` → Allan variance
- [ ] Run Kalibr in Docker; commit the results as `turkey_ros/config/<serial>.yaml`
- [ ] Compare with factory calibration (driver `camera_info` / TF) and document the differences

### Odometry & loop closure (M2–M5)
- [ ] **D4** `static_start`: 3 s still, short walk (sanity, start-up behaviour)
- [ ] **D5** `loop`: 30–100 m closed loop, end on the start marker, 2–3 laps
- [ ] **D6** `figure8`: two loops sharing a corridor (loop detection from different headings)
- [ ] **D7** `fast`: aggressive motion and quick turns (robustness)
- [ ] **D10** `aliasing`: repetitive corridors/aisles/shelving (false-loop stress test)
- [ ] Repeat D5 in **interleave** laser mode (front-end + depth source checks)
- [ ] Low light / mixed lighting variant of D5

### Dynamic scenes (M4)
- [ ] **D8** `dynamic`: people walking through view, same route as D5
- [ ] **D9** `dynamic_large`: a large object (cart, forklift, door) crossing or filling the view

### Multi-session & lifelong (M6–M8) — the core of this project
- [ ] **D11** `session_a` / `session_b`: same route, different days, no deliberate changes
- [ ] **D12** `kidnap`: cover the lens for ~3 s mid-run, keep walking
- [ ] **D13** `before_change` / `after_change` pairs:
  - [ ] Pair 1: move 2–3 large items (shelves, boxes). Write down exactly what moved, with photos
  - [ ] Pair 2: remove items and add new ones
  - [ ] Pair 3: the same changes at a different time of day (lighting)
- [ ] **D14** multi-week series: the same route weekly for ≥ 4 weeks while the space naturally
      changes; surveyed AprilTags mandatory (repeatability metric, M10)
- [ ] **D15** `change_live`: the camera watches while someone moves objects in view

### Long-term operation in changing spaces (M12)
- [ ] **D19** `busy_floor`: the same route on ≥ 5 days with people walking through and carts
      moving; note the camera height and tilt. Record one quiet (static) session as reference
- [ ] **D20** `pallet_days`: a space where pallets or box piles change daily (warehouse,
      loading area, storeroom) over ≥ 2 weeks. Photograph and sketch the pallet areas each day
      (ground truth for the proposed zones)

### Outdoor (secondary target)
- [ ] **D16** `outdoor`: shade → sun transition (IR saturation check), 100–300 m loop
- [ ] **D17** `outdoor_dusk`: low light

### On the robot (M9+)
- [ ] Measure and record the camera mount (photo + `base_link → camera` measurements)
- [ ] **D18**: drive the D5/D13 routes on the robot (realistic motion and vibration)
- [ ] **D21** `aisles_wheels`: robot with wheel encoders recorded alongside: long straight
      aisles at constant speed, stop-and-go with multi-minute stops, one lens-cover blackout;
      AprilTags at surveyed positions (M13; 📖 HB §II.3)
- [ ] Repeat **D2** after ≥ 4 weeks on the robot: does the calibration drift? (📖 HB §II.2.3)

---

## Field testing

Live tests on the real system. Record a bag of every field test (the capture tool can run
alongside) so failures can be replayed offline.

- [ ] **F1 — Handheld live**: run Turkey live with Foxglove; walk D5 and D6 routes. Pass: no
      resets, loop closes visibly, end-point error < 0.5 % of path length.
- [ ] **F2 — Robot + Nav2**: navigate a sequence of 10 goals in a mapped space. Pass: ≥ 9/10
      reached, no localization jumps > 10 cm.
- [ ] **F3 — Relocalization**: start the robot at 10 random poses in a saved map. Pass: ≥ 9/10
      relocalize within 5 s.
- [ ] **F4 — Changed environment**: rearrange large objects, then repeat F2 and F3. Pass: same bars;
      the change regions appear in `/changes`.
- [ ] **F5 — Dynamic**: F2 with people walking around. Pass: same bars as F2.
- [ ] **F6 — Endurance**: 2 h continuous operation. Pass: no crash, no memory growth beyond the
      documented budget, real-time maintained.
- [ ] **F7 — Outdoor**: D16 route live. Pass: no divergence; drift documented.
- [ ] **F8 — Jetson**: F1, F2 and F6 on the Jetson Orin.

---

## Definition of "solid" (v1.0 release criteria)

Turkey v1.0 is declared when **all** of these hold, with the evidence linked from
`docs/benchmarks.md`:

- [ ] **Accuracy**: EuRoC full-system ATE within 1.2× of the best published open-source
      stereo-inertial result on each sequence (ORB-SLAM3 / VINS-Fusion / Basalt)
- [ ] **Loop closure precision**: zero false loops across all benchmark and D-series data
- [ ] **Lifelong**: D13 and D14 targets met (pruning, relocalization ≥ 95 %, bounded map)
- [ ] **Dynamic**: D8 and D9 targets met
- [ ] **Changing spaces**: M12 exit targets met on D19 and D20 (height band + exclusion zones)
- [ ] **Field**: F1–F6 passed (F7 and F8 documented)
- [ ] **Real time**: 30 Hz on x86 and Jetson Orin
- [ ] **Robustness**: no crash in 10 h cumulative field operation
- [ ] **Beyond ATE** (📖 HB §18.8): tracking ≥ 99 % of the time and relocalization ≥ 95 % on
      all D-series data; pose repeatability at markers < 5 cm across D14; p99 latency, memory
      growth and Jetson power documented; every sequence reported, failures included
- [ ] **Ground robot**: M13 exit met on D21
- [ ] **Teaching**: every module has its tutorial chapter; the "reproduce our results"
      walkthrough works on a clean machine with only Docker
