# 10. Measuring a SLAM system

**Goal.** Decide whether a change is an improvement, and find problems a single number hides.
Theory: [ch. 11](../theory/11_evaluation.md).

## Code tour

| Tool | What |
|------|------|
| `tools/evaluate.py` | ATE (SE(3)-aligned) and RPE with evo |
| `tools/metrics.py` | 4-DoF ATE (yaw + translation only), drift over 1/5/10 m in % and °/m, tracking %, loop precision and **recall against ground-truth revisits**, p99 / max frame time, peak RAM and RAM growth |
| `tools/regression_report.py` | runs every registered sequence (`tools/benchmarks.yaml`) and compares with the committed baseline; `--starts` averages start frames; `--set` overrides config; `--ci` checks determinism |
| `tools/analyze_loops.py` | every loop vs. ground truth, and its predicted σ |

## Run it

```bash
tools/regression_report.py --starts 0 4 8 --jobs 8                                   # A
tools/regression_report.py --starts 0 4 8 --jobs 8 --set estimator.smoother_lag_s=3.0  # B
```

Compare the two reports' mean rows, and both tables: "Results" and "Drift, robustness, loops
and resources".

## What you should see

The second table is where problems show. When it was introduced it immediately found three:
* single frames stalling for up to 67 s (voxel rebuilds);
* memory growing 840 MB/min (voxel change tracking);
* a map tilted by the pose graph (MH_02: 4-DoF ATE worse for SLAM than for the odometry).

## Experiments

1. Run one sequence from start frames 0, 4, 8, 12, 16 with identical code. How far apart are the
   ATEs? That spread is the noise any single-run comparison has to beat.
2. Compute 4-DoF and SE(3) ATE for the same run. When do they differ, and what does a large
   difference mean?
3. Find a sequence where "Revisits found" is below 1 and look at the trajectory. Which return
   went unnoticed, and why (lighting, viewpoint)?

## Lessons

* **Average start frames.** Single-run VIO ATE moves by ±50 % per sequence for harmless changes;
  two decisions in this repository were nearly made on noise.
* **One binary, config switches.** Comparing two builds compares everything else that changed
  too. `--set` A/Bs isolate one decision.
* **Report what fails.** Failed runs are rows, not omissions; tails (p99, max) matter more than
  medians for a robot.
* **Determinism is a property you test.** The CI clip runs twice and must match byte for byte;
  the ROS replay must match the offline runner, under load too.
