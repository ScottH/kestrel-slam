# 8. The voxel map and change detection

**Goal.** Know which **space** is free (for Nav2), and report where objects appeared or
disappeared, across sessions. Theory: [ch. 10](../theory/10_volumetric_mapping.md).

## Code tour

`kestrel/mapping/voxel_map.hpp`, `VoxelMap`, built on OctoMap:

| Step | Where |
|------|-------|
| Depth → points (every 4th SGBM pixel, no flying pixels), one point per half-voxel | `cloudFromDisparity()`, `reduceCloud()` |
| Rays on 8 threads (one azimuth sector each), keys in sorted vectors; free space stops 2 voxels short of each surface | `apply()` |
| One octree descent per voxel: old class, clamped update in place, new class | `apply()` |
| Hysteresis + dwell (≥ 1 s, ≥ 3 scans) → appeared / disappeared, plus the neighbourhood test; change state kept only while a voxel is changing | `apply()`, `nearSurface()` |
| The 2-D grid for Nav2 (a height band above the floor) | `projectGrid()`, `saveMapServerGrid()` |
| Rebuild after large loop corrections; pruning and inner-node refresh every 10 scans | `rebuild()`, `maintain()` |

## Run it

```bash
R=/ws/install/kestrel_core/lib/kestrel_core/run_vio
$R /data/datasets/euroc/V1_02_medium /ws/src/kestrel_slam/kestrel_core/config/euroc.yaml /data/results/v1 --foxglove --rate 1
/ws/src/kestrel_slam/tools/render_map.py /data/results/v1      # a picture of voxels + grid
/ws/src/kestrel_slam/tools/voxel_report.py --jobs 3             # accuracy vs. the laser scan, false changes
```

## What you should see

* V1_02: 92 % of the voxels lie within 10 cm of the Leica laser scan (median 4 cm).
* Unchanged scene pairs: no object-sized false change regions.
* `run_stats.json` → `voxels`: integration time per scan (median about 26 ms on V1_02, 71 ms
  in the large machine hall), octree size, voxels with change state, a time breakdown per stage.

## Experiments

1. `--set mapping.change_neighborhood_m=0`: switch off the neighbourhood test on an unchanged
   pair. Thousands of false changes appear: depth noise plus a few centimetres of cross-session
   pose error shift every wall by a voxel.
2. `--set mapping.max_integration_range_m=3.0`: compare the integration time with the change in
   completeness (`voxel_report.py`).
3. Watch the memory: `run_stats.json` → `rss_peak_mb`, `heap_in_use_mb`, `heap_free_mb` on
   MH_04.

## Lessons

* **Profile one cause at a time.** Memory and time had five separate causes: change state for
  every voxel, three tree walks per voxel, a whole-tree refresh per scan, per-key allocations,
  and change tracking inside rebuilds. Two plausible fixes (`malloc_trim`, interleaved
  threading) did nothing or made things worse; measuring showed it.
* **The floor is a slab.** Stereo smears the floor over 15 cm; a grid band starting at its centre
  painted everything black.
