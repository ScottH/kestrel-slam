# 4. Moving objects

**Goal.** People, carts and forklifts must not become landmarks, and must not pull the estimate
along with them. Theory: [ch. 07](../theory/07_dynamic_objects.md).

## Code tour

Four mechanisms, each cheap, each catching what the others miss:

| Mechanism | Where |
|-----------|-------|
| **Gate** against the IMU prediction: an observation far from where the IMU says the point should be is rejected | `VioEstimator::addVisualFactors` (`gate_reprojection_px`) |
| **Confirmation delay**: a new landmark must persist ≥ 0.09 s, so a mover cannot slip in during a pause | `dynamic.min_confirmation_s` |
| **Flag and remove**: after the solve, landmarks with large residuals are flagged and their *already added* factors are removed from the window (GTSAM `factorsToRemove`); an avalanche guard distrusts a solve that would flag most of what is seen | `collectOutliers()`, `queueFactorRemovals()` |
| **Heat grid**: image cells where flags keep happening block new detections | `kestrel/frontend/dynamic_heat_grid.hpp` |

External masks (people from a segmentation network) enter through `run_vio --masks DIR`, or the
ROS node's `mask` topic.

## Run it

```bash
R=/ws/install/kestrel_core/lib/kestrel_core/run_vio
C=/ws/src/kestrel_slam/kestrel_core/config/tumvi_512.yaml
$R /data/datasets/tumvi/room1_512_16 $C /data/results/dyn --inject-dynamic --foxglove --rate 1
/ws/src/kestrel_slam/tools/dynamic_ablation.py      # clean / M4 off / M4 on / oracle mask
```

`--inject-dynamic` paints a large box crossing the view into both images. In Foxglove, flagged
tracks turn red and the heat grid shows where the box went.

## What you should see

The injected object makes the M3-only estimator diverge (metres of error). With M4 the error
stays at a few centimetres, close to the oracle-mask upper bound (benchmarks, M4 ablation).

## Experiments

1. `--set dynamic.enable=false` with `--inject-dynamic`: how far does the estimate get dragged?
2. Make the mover slow (`test_dynamic`: a box at ≤ 0.3 m/s covering 30 % of the features). It
   is followed: a slow coherent mover looks like ego-motion to the camera. This is the documented
   limit, and the reason for masks and for standstill handling ([03_vio.md](03_vio.md)).
3. Pass `--oracle-mask`: the upper bound for any segmentation network.

## Lessons

* **Remove what got in, not just what comes next.** Flagging a moving landmark is not enough:
  its factors already in the window keep pulling. Removing them improved even *clean* data.
* **Average before deciding.** A single run said "M4 makes room1 worse"; averaged over start
  frames it did not ([10_evaluation.md](10_evaluation.md)).
