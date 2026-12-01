# 0. Reproduce our results

Everything below needs only Docker. Expect about 30 minutes for the first build and the CI
clip, and a few hours of downloads for the full benchmark set.

## 0.1 Build and test

```bash
git clone https://github.com/ScottH/kestrel-slam.git && cd kestrel-slam
export KESTREL_DATA_DIR=$PWD/data            # datasets, maps, results live here
docker compose build                         # the dev image (~10–15 min the first time)
docker compose run --rm test                 # build + all unit tests (~80 tests)
```

All tests must pass. They include end-to-end checks in synthetic worlds: a 20 m circle with
exact ground truth, a box that appears and disappears, a stop with a person walking past. Most
print their measured numbers, so read the log, not just the verdict.

## 0.2 The 40-second clip (what CI runs)

CI runs the whole pipeline on the first 40 s of TUM-VI room1, plus the ORB vocabulary:

```bash
curl -L -o /tmp/ci.tar.gz \
  https://github.com/ScottH/kestrel-slam/releases/download/ci-data-v1/kestrel_ci_data.tar.gz
mkdir -p $KESTREL_DATA_DIR && tar -xzf /tmp/ci.tar.gz -C $KESTREL_DATA_DIR
docker compose run --rm shell /ws/src/kestrel_slam/tools/regression_report.py --ci
```

You should see `✅ pass`, a VIO ATE of about 1.5–2 cm and a SLAM ATE of about 1.4 cm, and
`Determinism: … identical`. The clip runs twice, and the two trajectories must match byte for
byte.

## 0.3 Watch it

```bash
docker compose run --rm -p 8765:8765 shell \
  /ws/install/kestrel_core/lib/kestrel_core/run_vio /data/datasets/ci/tumvi_room1_40s \
  /ws/src/kestrel_slam/kestrel_core/config/tumvi_512.yaml /data/results/watch --foxglove --rate 1
```

Open [Foxglove](https://app.foxglove.dev), connect to `ws://localhost:8765`, and import
`tools/foxglove/kestrel_layout.json`. [visualization.md](../visualization.md) explains every
panel.

## 0.4 The full benchmark set

| Data | Where | Into `$KESTREL_DATA_DIR/datasets/` |
|------|-------|------------------------------------|
| TUM-VI room1–6 (512×512, 16 bit) | `https://cdn2.vision.in.tum.de/tumvi/exported/euroc/512_16/dataset-room<N>_512_16.tar` | `tumvi/room<N>_512_16/` |
| EuRoC MH_01–05, V1_02 | ETH ASL (the EuRoC MAV dataset page) | `euroc/<name>/` (the folder that contains `mav0/`) |

Then:

```bash
docker compose run --rm shell /ws/src/kestrel_slam/tools/regression_report.py --jobs 4
docker compose run --rm shell /ws/src/kestrel_slam/tools/regression_report.py --starts 0 4 8 --jobs 8
```

The first command reproduces the committed baseline `tools/regression_baseline.json`. On a
different CPU, expect ATE within a few millimetres: floating-point results differ slightly
between machines, while on one machine they are bit-identical. The second averages three start
frames per sequence. Use it for every decision, because single runs of a VIO are chaotic (±50 %
per sequence; [10_evaluation.md](10_evaluation.md)).

## 0.5 The other reports

| Report | Command | Chapter |
|--------|---------|---------|
| Loops vs. ground truth | `tools/analyze_loops.py /data/results/regression/<seq>` | 5 |
| Moving-object ablation | `tools/dynamic_ablation.py` | 4 |
| Relocalization | `tools/relocalization_report.py` | 6 |
| Lifelong chains | `tools/lifelong_report.py --chains tumvi_rooms` | 7 |
| Voxel accuracy + false changes | `tools/voxel_report.py --jobs 3` | 8 |
| ROS node = offline runner | `tools/ros_replay_check.py` | 9 |

Every number in [benchmarks.md](../benchmarks.md) names the command that produced it.
