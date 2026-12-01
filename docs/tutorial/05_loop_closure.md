# 5. Loop closure

**Goal.** Recognise a place seen before, measure the relative pose precisely, and correct the
accumulated drift without ever making the odometry jump.
Theory: [ch. 08](../theory/08_place_recognition_and_loop_closure.md).

## Code tour

`kestrel/loop/loop_closer.hpp`, `LoopCloser` (its own thread live, inline offline):

| Step | Where |
|------|-------|
| ORB on each keyframe, sub-pixel stereo depth | `describe()` |
| Bag-of-words (FBoW) query, normalized score, recent past excluded, temporal consistency | `detectLoop()`, `kestrel/loop/place_recognizer.hpp` |
| Verification: ratio-tested matches, EPnP-RANSAC + LM refinement, ≥ 80 inliers, and the **covariance** of the result (per-point reprojection Jacobians weighted by stereo depth uncertainty, + 2 % of the loop length) | `verify()`, `loopNoise()` |
| Uncertain loops (σ > 4 cm) are not used | `detectLoop()` |
| iSAM2 pose graph: stiff odometry edges, **attitude factors** (roll/pitch held to gravity), the loop edge; a χ² check after optimizing removes inconsistent loops | `addOdometryNode()`, `addAttitude()`, `addLoopConstraint()` |
| `map → odom` correction | `optimize()`, `SlamSystem` |

## Run it

```bash
R=/ws/install/kestrel_core/lib/kestrel_core/run_vio
$R /data/datasets/tumvi/room2_512_16 /ws/src/kestrel_slam/kestrel_core/config/tumvi_512.yaml /data/results/r2
/ws/src/kestrel_slam/tools/analyze_loops.py /data/results/r2
```

`analyze_loops.py` checks every accepted loop against ground truth: its error, and whether that
error lies within the loop's predicted σ.

## What you should see

* room2: about 150 loops, 0 wrong;
* SLAM ATE about 2 cm, against 12 cm for the odometry alone;
* predicted covariance: median |e|/σ about 1.5 (a consistent 3-D Gaussian gives 1.54).

Over the 12 benchmark sequences: SLAM ATE 2.9 cm, loop precision 0.995 (benchmarks, M10 loop
robustness).

## Experiments

1. `--set loop_closure.attitude_sigma=0` (no attitude factors) on EuRoC MH_02. The SE(3) ATE
   hardly changes, while the 4-DoF ATE (tools/metrics.py) gets much worse: the map tilts.
2. `--set loop_closure.loop_covariance_from_pnp=false` (fixed 5 cm / 1.1° sigma): count the
   loops more than 0.2 m off.
3. `--set loop_closure.min_inliers=40`: wrong loops appear. Find them with `analyze_loops.py`.

## Lessons

* **A robust kernel can hide the loop you need most.** After 0.77 m of drift a genuine loop was a
  15σ "outlier" to Cauchy. Kestrel keeps Gaussian loop edges, verifies strictly, and checks
  consistency after optimizing.
* **Metrics that alignment cannot fool.** A tilted map looked fine under SE(3) alignment. Only
  the 4-DoF ATE showed it (MH_02: 10.3 cm SLAM vs. 4.9 cm odometry), and attitude factors fixed
  it.
* **Check a covariance against the truth.** The first PnP covariance was overconfident (70 % of
  loops within 3σ instead of 99 %) and let *more* bad loops in. Fitting the missing
  length-dependent term against 2950 loops, and then dropping the uncertain loops, fixed both.
