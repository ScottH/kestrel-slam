# 10 — Volumetric Mapping and Change Detection

> **Why this chapter exists.** The sparse map of features is excellent for *localization* but
> useless for *navigation*: a planner needs to know which space is free and which is blocked.
> Turkey therefore also builds a **dense volumetric map** from the camera's depth images, and
> because the environment changes, the map must be able to *un-learn* obstacles that were moved
> away and report where changes happened.

Primary references: **[Moravec85]**, **[Thrun05]** ch. 9 (occupancy grids),
**[Hornung13]** (OctoMap, clamping), **[Amanatides87]** (voxel traversal), **[Teschner03]**,
**[Niessner13]** (spatial hashing), **[Curless96]**, **[Newcombe11]**, **[Oleynikova17]**
(TSDF-based mapping).

---

## 1. Intuition

Chop space into small cubes (**voxels**, default 5 cm, `voxel_size_m`). For each voxel keep a
belief "how likely is it occupied?". Every depth pixel is a ray from the camera: the space along
the ray up to the measured surface was seen **free**, and the voxel at the end is **occupied**.
Accumulate many rays from many viewpoints and the belief sharpens. If something is removed, rays
start passing through where it was, and the belief must flip back to free. Making that flip
happen *quickly* is the main design problem for changing environments.

---

## 2. Occupancy in log-odds

For a voxel with occupancy probability $p$, store the **log-odds**
$l = \log\frac{p}{1-p}$. Under the standard assumption that voxels are independent and the world
is static between updates, Bayes' rule for a new measurement $z$ becomes a **sum**:

$$
l \leftarrow l + \underbrace{\log\frac{p(\text{occ}\mid z)}{1-p(\text{occ}\mid z)}}_{\text{inverse sensor model}} - l_0 ,
$$

where $l_0$ is the prior log-odds (0 for $p_0 = 0.5$). The **inverse sensor model** says how much
one observation shifts belief: $l_{\text{hit}} = \mathrm{logit}(p_{\text{hit}})$ for the endpoint
voxel, $l_{\text{miss}} = \mathrm{logit}(p_{\text{miss}})$ for voxels the ray passed through.
With OctoMap's defaults [Hornung13]:

| | probability | log-odds |
|---|---|---|
| hit | 0.7 | +0.847 |
| miss | 0.4 | −0.405 |
| clamp max | 0.97 | +3.476 |
| clamp min | 0.12 | −1.992 |

Additions instead of multiplications, and one float per voxel: cheap.

---

## 3. Clamping: what makes change possible

Without limits, a voxel observed occupied 100 times has $l = 84.7$. After the object is removed,
it takes $84.7/0.405\approx 210$ "free" observations before the voxel flips. In practice it never
does, and the map keeps a ghost of the pallet forever. The static-world assumption of §2 is
exactly what fails in a changing environment.

**Clamping** limits $l$ to $[l_{\min}, l_{\max}]$. A fully confident occupied voxel then needs
only $3.476/0.405\approx 9$ free observations to drop below $p = 0.5$. Clamping is effectively a
statement that *no observation history makes us more than 97% sure*, which is the honest thing to
say about a world that changes. It also bounds the dynamic range, which allows compact storage.

The clamping bounds set a trade-off. Tighter bounds react faster to change but are more easily
disturbed by noise and by people walking through ([Ch. 07](07_dynamic_objects.md)). Turkey
starts from OctoMap's values and exposes them for tuning.

---

## 4. Ray casting: the 3-D DDA

For each depth pixel, we need the exact list of voxels the ray passes through.
**Amanatides–Woo** [Amanatides87] traverse a uniform grid with additions only:

1. Start in the voxel containing the ray origin $\mathbf{o}$, with direction $\mathbf{d}$.
2. For each axis $a$, compute `step[a]` $=\pm1$ (sign of $d_a$), `tMax[a]` (the ray parameter at
   which it crosses the first voxel boundary on that axis), and `tDelta[a]` $= s/|d_a|$ (the
   parameter distance between boundaries, with $s$ the voxel size).
3. Loop: move along the axis with the smallest `tMax`, i.e. `voxel[a] += step[a]` and
   `tMax[a] += tDelta[a]`, until reaching the endpoint voxel.

Every visited voxel except the last gets a *miss* update, and the last gets a *hit*. Two
refinements matter:

* **Deduplicate per scan.** Many rays from one depth image pass through the same voxels near the
  camera. Collect a *set* of free voxels and a set of occupied voxels per scan, give occupied
  priority, and apply each voxel's update once. Otherwise near-camera voxels get absurdly many
  updates (OctoMap does the same).
* **Range limit.** Stereo depth noise grows as $Z^2$ ([Ch. 02](02_cameras_and_stereo.md) §4.1).
  Beyond `max_integration_range_m` (default 5 m), Turkey only clears free space up to the limit
  and does not insert the endpoint.

The cost per keyframe is roughly (number of rays) × (voxels per ray). With a 4× subsampled 848×480
depth image (~25 k rays) and up to 100 voxels per ray, that is a few million voxel visits.

Two more refinements came out of Turkey's tests (M8):

* **One ray per endpoint voxel** ("discrete" update). Far away, many pixels end in the same voxel.
  Merging endpoints first and casting one ray per voxel cut a realistic 25 k-point scan from
  510 ms (random points, the worst case) to 131 ms on a laptop CPU, and 51 ms on a desktop.
  That is still more than the 15 ms once hoped for; at 2 scans/s in the loop-closure thread it is
  affordable, and §10 lists the levers.
* **Stop clearing short of the surface.** A ray that grazes the floor far away passes through
  floor voxels right next to where it ends and "confirms" them free. Seen head-on in the next
  session, they "appear": a false change. Turkey's rays clear free space only up to two voxels
  before their endpoint. In the synthetic test this removed every false change.

---

## 5. Storage: voxel hashing

A dense 3-D array for a 100 m × 100 m × 3 m building at 5 cm resolution has 240 million voxels,
mostly unknown. Instead, store only observed voxels in a **hash map** keyed by integer
coordinates $(\lfloor x/s\rfloor, \lfloor y/s\rfloor, \lfloor z/s\rfloor)$ [Niessner13]. A classic
hash function for such keys XORs the coordinates multiplied by large primes [Teschner03]:

$$
h(i,j,k) = (i\cdot 73856093)\oplus(j\cdot 19349663)\oplus(k\cdot 83492791).
$$

Hashing gives $O(1)$ access, unbounded extent (the robot can drive anywhere), and memory
proportional to the observed volume. OctoMap's octree is the alternative: it is more compact for
large uniform regions and supports multi-resolution queries, but is slower to update.

---

## 6. Change detection with hysteresis

For planning we need the *current* state. For lifelong mapping we also want to know **what
changed and where**. Each voxel carries a small state machine:

```
             l > l_occ for ≥ t_dwell                l < l_free for ≥ t_dwell
  UNKNOWN ───────────────────────────► OCCUPIED ────────────────────────────► FREE
     │                                    ▲                                    │
     └────── l < l_free for ≥ t_dwell ────┼──► FREE ── l > l_occ for ≥ t_dwell ┘
```

* Two thresholds $l_{\text{occ}} > 0 > l_{\text{free}}$ (**hysteresis**) prevent flickering when
  $l$ hovers around 0.
* A **dwell time** requires the new state to persist before it is confirmed. A person walking
  through a voxel for half a second is not a change.
* A confirmed transition OCCUPIED → FREE emits a **disappeared** event, and FREE → OCCUPIED an
  **appeared** event, with timestamp and voxel. UNKNOWN → anything is just exploration, not change.

The events are published as a point cloud (`/changes`) and aggregated over time. They feed both
the operator ("what moved in the warehouse today?") and the sparse map: a disappeared region is a
strong hint that persistence filters ([Ch. 09](09_lifelong_mapping.md)) of points there should be
re-evaluated.

---

### 6.1 The neighbourhood test (found on real data)

On real stereo data, hysteresis and dwell alone left thousands of false changes between two
recordings of the same room. Depth noise of 6–10 cm at 1–2 m, plus 2–3 cm of cross-session pose
error, shift every surface by about a voxel, so the front of a wall "appears" and the back
"disappears". The shift is *systematic*, so a dwell time cannot remove it. Turkey therefore asks
the neighbourhood (`change_neighborhood_m`, 15 cm):

* **appeared** only if no *established* surface (occupied for more than 30 s) was within the
  radius, so the other voxels of a newly appearing object do not hide each other;
* **disappeared** only once no occupied voxel is left within the radius. A removed object empties
  its neighbourhood within seconds; a jittering surface never does, and its pending event expires
  after 30 s.

This removed 99.8 % of the false changes on TUM-VI and EuRoC (`docs/benchmarks.md`). The cost:
changes within 15 cm of a persistent surface are not reported, for example the lowest layer of a
pallet standing on the floor. The object as a whole still is.

---

## 7. A 2-D grid for Nav2

Nav2 consumes `nav_msgs/OccupancyGrid`: a 2-D grid with values 0 (free), 100 (occupied) and −1
(unknown). Project the voxel map onto it column by column, within a height band
$[z_{\min}, z_{\max}]$ (`grid_min_height_m`, `grid_max_height_m`). The band excludes the floor and
anything above the robot:

* **occupied** if any voxel in the band is OCCUPIED,
* **free** if at least one voxel in the band was observed and all observed ones are FREE,
* **unknown** otherwise.

The floor itself must not count as an obstacle. That is why $z_{\min}$ sits a few centimetres
above the floor. With stereo depth, the floor is not a sheet but a *slab* about 15 cm thick (EuRoC
V1). Turkey takes the busiest low layer as the floor and climbs to the top of the slab (the
highest consecutive layer with at least a quarter of the peak), and starts the band above that.
Starting from the slab's centre put the floor's upper layers into the band, and the whole grid
turned black.

---

## 8. Keeping the map consistent with loop closures

Voxels are integrated with the poses known *at the time*. When a loop closure corrects the
trajectory by 30 cm, the voxel map is now inconsistent: a double wall appears. There are three
options:

1. **Rebuild:** keep a subsampled point cloud per keyframe in its *own* camera frame, and when the
   pose graph moves keyframes significantly, clear the map and re-integrate all clouds with the
   new poses. This is simple and exact, and Turkey's choice, run in a background thread.
2. **De-integration:** subtract a keyframe's old contribution and re-add it at the new pose, as
   done for TSDF fusion in BundleFusion. This is cheaper per correction but needs to remember
   each update.
3. **Submaps:** integrate into local submaps attached to keyframes and move the submaps rigidly
   (Voxblox-style extensions). This scales best to very large maps, and is a future option.

---

### 8.1 Time and memory on a real hall (M10)

The memory and latency metrics (benchmarks, M10) showed the voxel map was the bottleneck on
EuRoC's machine hall (MH_04): **1.9 GB of RAM, growing 870 MB/min, and single frames stalled for
up to 35 s** when a rebuild ran. Profiling one change at a time found five causes:

| Cause | Fix |
|---|---|
| Change state (`Track`) for **every voxel a ray ever crossed**, mostly free space | Keep it only while a voxel's class is changing, or for 30 s after it became occupied (the neighbourhood test needs "established"); steady voxels read their state from the octree |
| Three octree walks per touched voxel: classify, update, classify | One descent to the leaf, then OctoMap's own clamped `updateNodeLogOdds` in place |
| `updateInnerOccupancy()` after every scan walked the whole tree | Every 10 scans, together with `prune()`, which merges identical (clamped) free space: 280 → 147 MB of octree |
| One heap allocation per key in hash sets (~285 k free voxels per scan) fragmented the heap | Packed 48-bit keys in **reused** vectors, sorted and de-duplicated; rays cast on 8 threads, each a contiguous azimuth sector (rays of neighbouring sectors share voxels only near the camera) |
| Rebuilds re-applied every scan **with change tracking**, so dwell never passed and millions of states were created and freed | Rebuild updates the octree only ("nothing changed in the world"); this alone took the heap's freed-but-held memory from ~650 MB to ~190 MB |

What did not help, and why it is recorded: `malloc_trim()` (the free memory was scattered
between live nodes, not in whole pages), and interleaving the rays across threads (every thread
crossed the same space near the camera, so merging their key sets cost more than casting the
rays on one thread).

Results on gpubox, same load, MH_04: peak RAM **1870 → 1059 MB**, growth **871 → 314 MB/min**,
rebuilds **32–35 → 8–9 s**, worst frame **35.5 → 9.3 s**, frame p99 **363 → 207 ms**,
integration **71 ms** median. Map quality is unchanged: V1_02 precision 92 %, and static-pair
false changes are down (MH_01→MH_02: 65 → 37 events).

**Still open.** Integration is 26 ms (V1_02) to 71 ms (MH_04) against a 15 ms target, because
a large hall's rays cross ~285 k free voxels per scan. A rebuild is still a stall of several
seconds, since it re-integrates every scan. Both point to the structural remedies in the
roadmap: keyframe-anchored submaps that move rigidly with loop corrections (no rebuild), and a
projective integrator on hashed voxel blocks (SLAM Handbook §5.4.4).

### 8.2 Rebuilding without stopping

A rebuild re-integrates every stored scan; on EuRoC MH_04 that is ~200 scans and froze the
loop-closure thread for 9 s (24 s on a laptop). Two ways out:

* **Submaps**: anchor each part of the map to a keyframe and move it rigidly when the pose graph
  corrects, so nothing is re-integrated. Clean, but change detection then has to compare voxels
  *across* submaps (a session's new scans against older submaps covering the same space), and
  the per-scan integration cost (set by the rays, not by the map's size) does not change.
* **Slicing** (Turkey): keep one map, but build its replacement gradually. On a large correction
  a fresh, empty octree is started; at every keyframe one stored scan is re-integrated into it at
  its corrected pose (`voxel_rebuild_scans_per_keyframe`). The current map meanwhile keeps
  serving the grid, change detection and new scans, which are also re-integrated in turn. Once
  the new map has caught up it replaces the old one, whose millions of nodes are freed on another
  thread. Slicing by scan count, not time, keeps results deterministic.

On MH_04 (laptop) the worst frame went from **23.6 s to 2.1 s** and the frame p99 from 510 to
448 ms; the sliced result equals the blocking rebuild exactly (`test_voxel_map`). The cost: for
the ~20–90 s a rebuild takes, the old (double-walled) map is what the planner sees. Submaps stay
on the roadmap for what slicing cannot do: unloading distant parts of a very large site.

### 8.3 A thread of its own, and stale rebuilds

Live, the loop closer has its own thread, so the odometry never waits for it; but the voxel map
was still part of its per-keyframe work, and on the big office loop that work (integration, the
dense stereo it needs, rebuild slices) was two thirds of the loop closer. Integration needs
nothing from place recognition except the keyframe's optimized pose, so it got a **thread of
its own**: the loop closer decides which keyframes are due a scan (the motion gate) and queues
them with their images; the voxel thread computes the disparity, integrates at the pose the
graph has *then*, and spends its idle time on rebuild slices. Replays (`deterministic`) keep
everything on one thread, so results stay byte-identical.

Two lessons from that office loop:

* **A rebuild can go stale before it finishes.** Loop corrections arrive in bursts while
  walking a loop: a slice-by-slice rebuild started at the first one (0.24 m) took 143 s, during
  which a 1.04 m correction arrived and had to wait, then forced a second full rebuild. Now a
  running rebuild is compared with the latest poses at every check and **restarted** if they
  moved beyond the rebuild thresholds: the scans it has not reached yet are integrated once, at
  the right poses. At the end of a run a rebuild that is still current is just finished.
* **Whole-tree walks hide in housekeeping.** Refreshing inner-node occupancy and pruning every
  10 scans took ~1.2 s per call on that map, and the map statistics asked OctoMap for its memory
  use (a count of every leaf) at every publish, under the voxel lock. Nothing reads inner nodes
  while mapping (every query reads leaves), so they are refreshed only before saving, pruning
  runs every 50 scans, and the size is cached. Integration per scan halved.

## 9. Occupancy versus TSDF

| | Occupancy (log-odds) | TSDF (truncated signed distance) [Curless96, Newcombe11, Oleynikova17] |
|---|---|---|
| Stores | probability occupied | distance to nearest surface + weight |
| Best for | planning, free-space reasoning, *change* | high-quality surface reconstruction (meshes) |
| Free space | explicit | only within the truncation band (explicit free space needs extra handling) |
| Handling change | natural with clamping | weights must be capped or decayed |
| Cost | lower | higher (weighted averages near surfaces) |

Turkey's goals are navigation and change detection, so it uses occupancy. A TSDF layer for
meshing could be added later.

---

## 10. In Turkey

Library: **OctoMap** [Hornung13] (Ubuntu's `liboctomap-dev`) for log-odds, clamping, octree
storage, ray keys and files. It uses an octree rather than the hashing of §5. Turkey adds the
policy.

| Concept | Where |
|---------|-------|
| `VoxelMap` on OctoMap: discrete ray casting, short-of-surface clearing, clamped log-odds, range limit | `turkey/mapping/voxel_map.hpp` |
| Hysteresis + dwell state machine, appeared / disappeared events | `VoxelMap::integrate()` |
| Depth from the stereo disparity (SGBM, shared with ch. 09), flying-pixel filter | `VoxelMap::cloudFromDisparity()`, `LoopCloser::updateVoxels()` |
| 2-D grid with an estimated floor; ROS map_server files (`grid.pgm`/`.yaml`) | `VoxelMap::projectGrid()`, `saveMapServerGrid()` |
| Rebuild after loop corrections (> 10 cm / 2°) | `VoxelMap::rebuild()`, `LoopCloser::maybeRebuildVoxels()` |
| Voxel map saved with the keyframe map (`<map>.voxels.ot`), so changes are detected across sessions | `SlamSystem::saveMap()` / `loadMap()` |
| Foxglove: `/map/voxels`, `/map/grid`, `/map/changes`, `/map/stats` and a top-down **Map** panel | `turkey/viz/foxglove_visualizer.hpp`, `docs/visualization.md` |
| Tests: appeared/disappeared only in the box, dwell, clamping, across sessions, grid, rebuild, depth, timing | `test/test_voxel_map.cpp` |
| Real data: accuracy vs. a laser scan, false change regions | `tools/voxel_report.py` (`docs/benchmarks.md`) |
| ROS topics | `turkey_ros` — **planned (M9)** |
| Parameters | `mapping.voxel_*`, `change_dwell_s`, `grid_*` |

**Making it faster** (if 2 scans/s are not enough): coarser voxels (10 cm: roughly 4–8× faster), a
sparser depth step (8: about 4×), shorter range, or a GPU or hashed-voxel library instead of the
octree (e.g. nvblox, Bonxai). Those are M10 topics.

---

## 11. Pitfalls

* **Integrating with an unconverged pose** (right after initialization or relocalization) smears
  the map. Integrate only keyframes with confident, loop-consistent poses.
* **Depth artifacts:** stereo depth "flying pixels" at object edges create false obstacles.
  Filter depth discontinuities, and require several hits before a voxel becomes OCCUPIED (that is
  part of what the dwell time does).
* **Laser projector off** means passive stereo depth only. Blank walls then produce holes, which
  become *unknown*, not free. That is correct behaviour, but it surprises people.
* **Dynamic objects** (people) passing through leave transient occupied voxels. Clamping and dwell
  time handle them, and semantic masks ([Ch. 07](07_dynamic_objects.md)) can exclude them from
  integration entirely.

---

## 12. Exercises

1. With the table of §2, how many consecutive *hits* does an unknown voxel need to exceed $p = 0.9$?
   How many *misses* does a clamped-occupied voxel need to fall below $p = 0.2$?
2. Implement the 3-D DDA in Python and verify on random rays that it visits exactly the voxels a
   brute-force sampling at 1/100 of the voxel size visits.
3. Estimate the memory of a hashed map of a 50 m × 30 m single-floor warehouse at 5 cm resolution,
   assuming only voxels within 0.5 m of observed surfaces or along observed rays are stored. Use
   16 bytes per voxel plus hash overhead.
4. Propose a rule that decides when a loop correction is large enough to trigger a full rebuild
   (§8). What quantities would you threshold?
