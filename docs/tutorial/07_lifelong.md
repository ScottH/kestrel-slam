# 7. Lifelong mapping

**Goal.** Over many sessions the world changes: pallets move, boxes disappear. Points of things
that are gone must leave the map, while points that are merely hidden must stay.
Theory: [ch. 09](../theory/09_lifelong_mapping.md) (persistence filters).

## Code tour

| Piece | Where |
|-------|-------|
| The persistence filter: the posterior that a point still exists, from its detections and misses, in constant time per update (log-space recursion) | `kestrel/mapping/persistence_filter.hpp` |
| Observations: dense stereo depth (SGBM) decides **occluded** (something in front), **seen through** (gone, for sure), or **surface present**; guided ORB re-detection decides detected or missed | `kestrel/mapping/persistence_observer.hpp` |
| Pruning, stale keyframes, new keyframes over changed areas, culling of repeated views on save | `LoopCloser::updatePersistence()`, `exportMap()` |

## Run it

```bash
/ws/build/kestrel_core/test_lifelong                              # synthetic: removed objects, occlusion
/ws/src/kestrel_slam/tools/lifelong_report.py --chains tumvi_rooms   # 6 chained sessions
```

## What you should see

* Synthetic: points of a removed object are about 90 % gone within 3 revisits; a person
  standing in front prunes nothing.
* Real data (static rooms, 6 chained sessions): false prunes ≤ 1.5 % per session,
  relocalization 1.1–1.3 s, cross-session error 2–3 cm.

## Experiments

1. Make the miss probability for "no depth" observations equal to a real miss
   (`mapping.persistence_*` in the config). The occlusion test fails: why?
2. Re-detect ORB freshly instead of with guided descriptors. Count the false misses on
   unchanged points.

## Lessons

* **A miss is not evidence until you know why.** Unguided ORB re-detection missed 57 % of
  unchanged points; guided descriptors at the predicted position fixed it.
* **"No depth" must stay distinguishable from "a point".** Depth-less keypoints stored as
  (NaN, 0, 0) were treated as 3-D points. One `hasDepth()` test, used everywhere, fixed it.
