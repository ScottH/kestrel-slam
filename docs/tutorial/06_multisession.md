# 6. Multi-session maps and relocalization

**Goal.** Save a map, start a later session inside it, find where you are (relocalize), and
continue in the same map frame. Theory: [ch. 08 §7](../theory/08_place_recognition_and_loop_closure.md).

## Code tour

| Piece | Where |
|-------|-------|
| The map file: keyframes (pose, ORB, 3-D points, persistence state), pose-graph edges, sessions; versioned, gzip | `turkey/map/keyframe_map.hpp` |
| Load as a fixed prior (default) or refinable | `LoopCloser::loadMap()` |
| Relocalize: **two verified matches at least 1 s apart that agree** on map ← odom; only then does `map → odom` exist | `LoopCloser::tryRelocalize()` |
| Join the map: the session's keyframes are inserted already in the map frame | `tryRelocalize()` |
| Save / load from the system and from ROS (`~/save_map`, `~/load_map`) | `SlamSystem::saveMap()`, `loadMap()` |

## Run it

```bash
R=/ws/install/turkey_core/lib/turkey_core/run_vio
C=/ws/src/turkey_slam/turkey_core/config/tumvi_512.yaml
$R /data/datasets/tumvi/room1_512_16 $C /data/results/s1 --save-map /data/maps/room1.yml.gz
$R /data/datasets/tumvi/room2_512_16 $C /data/results/s2 --load-map /data/maps/room1.yml.gz
grep relocalized /data/results/s2/run_stats.json
/ws/src/turkey_slam/tools/relocalization_report.py
```

## What you should see

The TUM-VI rooms relocalize in each other's maps within 1–3 s, at 2–4 cm cross-session error.
EuRoC MH_02/03 relocalize in MH_01 within 1–4 s. MH_04/05 need 7–8 s after their first view of
mapped space (dark, fast): an open roadmap item.

## Experiments

1. `--set loop_closure.reloc_min_separation_s=0`: accept two agreeing matches 0.1 s apart. On
   room5 started mid-motion this once produced a 15° wrong relocalization. Why can two nearly
   identical views "agree" without being right?
2. Start a session with `--start-frame 400` (mid-motion) and compare the time to relocalize.
3. Relocalize with `mapping.fix_loaded_map: false` and compare the stored map before and after.
4. Localization only: `tools/relocalization_report.py --localization-only --maps-from <an earlier
   report>` runs the queries in the same maps with `mapping.localization_only: true`. Compare the
   cross-session error and the *Loop closer [s]* column with mapping mode. Then also forbid loops
   within the session (the `frozen() ||` case in `LoopCloser::detectLoop`'s filter): MH_04/05
   lose most of their loops and their error grows. Where does a frozen map stop helping?

## Lessons

* **Agreement must be independent.** Two matches a few frames apart see nearly the same image,
  so they agree almost by construction. Requiring 1 s between them makes the odometry in between
  part of the check.
* **Until relocalized, there is no map frame.** The node publishes `map → odom` only once
  `localized` is true; a guess would put the robot confidently in the wrong place.
