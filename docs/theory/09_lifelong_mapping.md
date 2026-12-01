# 09 — Lifelong Mapping in Changing Environments

> **Why this chapter exists.** This is Kestrel's main reason to exist. A map built on Monday
> describes Monday. By Friday pallets have moved, a shelf has been added, a door is open that was
> closed. If the map still believes in Monday's pallet, the robot will try to localize against
> features that no longer exist, or worse, against a pallet that now sits somewhere else. This
> chapter shows how to decide, *with probabilities rather than ad-hoc counters*, when a map
> feature has gone.

Primary references: **[Rosen16]** (the persistence filter, the core of this chapter),
**[Biber05]** (dynamic maps at multiple timescales), **[Churchill13]** (experience-based
navigation), **[Muhlfellner16]** (summary maps), **[Krajnik17]** (FreMEn), **[Labbe19]**
(RTAB-Map memory management), **[Shi20]** (OpenLORIS-Scene, a benchmark for exactly this problem).

---

## 1. Intuition: semi-static worlds

Split the world by how long things stay put:

* **static:** walls, columns, fixed shelving. Lifetime: the building's;
* **semi-static:** pallets, furniture, parked vehicles, boxes. They stay put for hours to weeks,
  then move;
* **dynamic:** people, moving vehicles. They move while observed ([Ch. 07](07_dynamic_objects.md)).

Semi-static objects are the hard case. While they are present they are *excellent* landmarks,
large and textured. When they leave, they become *misleading* ones. We want to keep using them
while they exist and drop them soon after they disappear, without dropping features just because
they were occluded for a moment.

The key insight of Rosen et al. [Rosen16]: model each feature's **survival time** $T$ explicitly,
and combine a prior over $T$ with a sequence of noisy detect/miss observations, using Bayes' rule.

---

## 2. The model

For one map feature (a map point in Kestrel):

* $T\ge0$: the unknown time at which the feature *vanishes*. Its prior has **survival function**
  $S(t) = P(T > t)$, with CDF $F(t) = 1 - S(t)$.
* $X_t = \mathbb{1}[T > t]$: whether the feature still exists at time $t$.
* At times $t_1 < t_2 < \dots < t_N$ we check whether the feature *should* be visible and obtain
  $y_i\in\{0,1\}$: **detected** (1) or **missed** (0).
* The detector is imperfect:
  $$P(y = 0\mid X = 1) = P_M\ (\text{missed detection}),\qquad P(y = 1\mid X = 0) = P_F\ (\text{false alarm}).$$
  These are `persistence_miss_probability` and `persistence_false_alarm_probability` in the config.

Observations are conditionally independent given $T$.

## 3. The posterior

Let $Y_N = (y_1,\dots,y_N)$. If the feature vanished at time $T$, the observations before $T$ came
from a present feature and those after it from an absent one:

$$
p(Y_N\mid T) = \prod_{t_i\le T}p(y_i\mid X=1)\prod_{t_i> T}p(y_i\mid X=0).
$$

This likelihood is **piecewise constant in $T$**. It only changes when $T$ crosses an observation
time. With $t_0 = 0$ and $t_{N+1} = \infty$, define for $i = 0,\dots,N$

$$
L_i = \prod_{k=1}^{i}p(y_k\mid 1)\prod_{k=i+1}^{N}p(y_k\mid 0),
\qquad\text{the likelihood if } T\in[t_i, t_{i+1}).
$$

Then the evidence (marginal likelihood) is a finite sum:

$$
p(Y_N) = \sum_{i=0}^{N}L_i\,\big[F(t_{i+1}) - F(t_i)\big].
$$

For a query time $t\ge t_N$, the event $X_t = 1$ means $T>t$, so all $N$ observations came
from a present feature, with likelihood $L_N$:

$$
\boxed{\ p(X_t = 1\mid Y_N) = \frac{L_N\,S(t)}{p(Y_N)}\ }
$$

### 3.1 A recursive, constant-time update

Storing all observations would make each update $O(N)$. Instead, keep three running quantities:

* $\Lambda_N = L_N = \prod_{k\le N}p(y_k\mid1)$,
* the *partial evidence* $E^-_N = \sum_{i=0}^{N-1}L_i[F(t_{i+1}) - F(t_i)]$ (all terms except $i=N$),
* the last observation time $t_N$.

When $y_{N+1}$ arrives at $t_{N+1}$, every hypothesis "$T$ before $t_{N+1}$" (all old terms,
**plus** the old open-ended term now truncated to $[t_N, t_{N+1})$) gains a factor $p(y_{N+1}\mid0)$:

$$
\begin{aligned}
E^-_{N+1} &= p(y_{N+1}\mid 0)\,\Big[E^-_N + \Lambda_N\big(F(t_{N+1}) - F(t_N)\big)\Big],\\
\Lambda_{N+1} &= \Lambda_N\,p(y_{N+1}\mid 1),\\
p(Y_{N+1}) &= E^-_{N+1} + \Lambda_{N+1}\,S(t_{N+1}).
\end{aligned}
$$

The update is $O(1)$ per observation and needs only three numbers per map point, so it is cheap
enough for every point in a large map. Because these products underflow after a few hundred
observations, implement them in **log space**, using
$\log(e^a + e^b) = \max(a,b) + \log(1 + e^{-|a-b|})$.

### 3.2 Choosing the survival prior

The simplest choice is **exponential**: $S(t) = e^{-t/\tau}$ with expected lifetime $\tau$
(`persistence_expected_lifetime_s`, default one week). It is memoryless, so the probability of
vanishing in the next hour does not depend on how long the feature has already existed. Rosen et
al. also discuss general priors, including uninformative ones over unknown timescales [Rosen16].
A natural extension is a per-class lifetime: walls ~years, furniture ~weeks, boxes ~days.

### 3.3 Worked examples (why this is better than counting misses)

Take $P_M = 0.2$, $P_F = 0.05$, $\tau = 7$ days. A point is detected once at $t_1\approx0$, then
missed $n$ times in a row at about the same later time $t$.

**Revisit after one day** ($F(1\,\text{d}) = 1 - e^{-1/7} = 0.133$). Approximately (all misses
at the same $t$):

$$
p(X_t = 1\mid Y) \approx \frac{0.867\cdot0.8\cdot0.2^{n}}{0.867\cdot0.8\cdot0.2^{n} + 0.133\cdot0.8\cdot0.95^{n}}
$$

| misses $n$ | 1 | 2 | 3 |
|------------|---|---|---|
| $p(\text{still there})$ | 0.58 | 0.22 | 0.06 |

**Revisit after 10 minutes** ($F = 1 - e^{-600/604800}\approx 0.00099$):

| misses $n$ | 3 | 5 | 6 |
|------------|---|---|---|
| $p(\text{still there})$ | 0.90 | 0.29 | 0.08 |

The **same evidence means different things depending on elapsed time**. Ten minutes after seeing
a pallet, three misses are probably occlusion or bad lighting. A day later, three misses mean it
is gone. A fixed "delete after $k$ misses" rule cannot express this. The prior does it
automatically.

---

## 4. Getting good observations: occluded versus gone

The filter is only as good as its $y_i$. For each stored map point that *should* be in the
current keyframe's view, Kestrel decides between **detected**, **missed** and **no observation**
using geometry and the depth image:

1. **Should it be visible?** Project the point (with the current, loop-corrected pose) into the
   current camera. It must fall inside the image, in front of the camera, within the viewing-angle
   and distance range at which its descriptor is valid.
2. **Compare predicted depth $\hat d$ with measured depth $d$** at that pixel (stereo or on-board
   depth, [Ch. 02](02_cameras_and_stereo.md)), using a tolerance $\tau_d$ that grows with
   $\hat d^2$ (depth noise model):
   * $d < \hat d - \tau_d$: **something is in front.** The point is occluded, possibly by a newly
     *appeared* object. → **No observation** (do not penalize the point).
   * $|d - \hat d|\le\tau_d$: the surface is where we expect. If a current descriptor matches
     nearby → **detected** ($y=1$), else → **missed** ($y=0$), e.g. the object was replaced by a
     different one at the same spot.
   * $d > \hat d + \tau_d$: **we see through where the point should be.** The surface is gone.
     → **missed**, and strong evidence: the depth itself contradicts the point's existence.
   * no valid depth: fall back to descriptor matching only, with a higher effective $P_M$.

This turns depth into evidence. Without it, occlusion and disappearance look identical, both as a
missing descriptor match, and the filter would either delete occluded features or keep vanished
ones for too long.

### 4.1 Three things the observation model needs (found by the M7 scenario test)

**Guided detection, not re-detection.** "Detected" must not mean "the feature detector happened
to fire near the predicted pixel again". ORB's detector repeatability under a 10–15 cm viewpoint
change was only about 50 %, so unchanged surfaces were "missed" 57 % of the time. That is far
above any reasonable $P_M$, and static points were pruned within a few sessions. Kestrel instead
computes the ORB descriptor *at the predicted position*, with the stored keypoint's orientation
(corrected by the camera's roll change) and pyramid level (corrected by the change in distance).
It compares that descriptor with the stored one. Measured miss rate on unchanged surfaces: **≈ 1 %**.
This is the same idea as ORB-SLAM's search-by-projection: use the geometry you know.

**Each observation type has its own likelihood.** "Seen through", where depth says the surface is
farther than the point, happens to a present point only on a gross stereo error. So its
$P(\text{missed}\mid\text{present})$ is 0.05 (`persistence_miss_probability_seen_through`),
not the 0.2 of a descriptor mismatch. Without depth, a miss may simply be an occluder, so
$P_M = 0.4$. The recursion of §3.1 allows a different likelihood per observation, so this costs
nothing. A removed object is then pruned after **two** revisits, at the posterior values the
equations predict.

**Dense depth.** Points over disparity holes only get descriptor-only, weak evidence. OpenCV's
block matcher left about 35 % holes on textured planes, and semi-global matching (`StereoSGBM`,
3-way) leaves almost none, at ≈ 50–80 ms per revisiting keyframe (loop-closure thread). What
remains is the left image band that the right camera cannot match at short range. A depth
camera's own depth stream (the Gemini 335Lg has one) would close that gap.

---

## 5. What the map does with the posteriors

* **Pruning:** remove map points whose $p(X_t = 1\mid Y)$ falls below
  `persistence_prune_threshold` (default 0.1).
* **Stale keyframes:** if most of a keyframe's points are pruned, remove it from the
  place-recognition database ([Ch. 08](08_place_recognition_and_loop_closure.md)). Its pose stays
  in the pose graph for consistency, but it will no longer cause false or failed relocalizations
  against a scene that no longer exists.
* **New structure:** live keyframes over a changed area are added to the map as usual, so the map
  *grows into* the new configuration. The next session localizes against the updated map. Kestrel
  marks a keyframe **changed** when many of the map points it checked were missed. Such keyframes
  are never culled, and the mark is saved with the map. (The first version forgot it on reload, and
  the next session culled the very keyframes that had re-mapped the changed area.)
* **Bounded size (culling):** when the map is saved, a keyframe that repeats the view of an older,
  kept keyframe (within 0.3 m and 15°) over an unchanged area keeps only its pose. Its features
  add nothing. A robot driving the same route every day then adds features only where something
  changed.
* **Persistence across sessions:** the three filter numbers per point are saved with the map
  (M6), so evidence accumulates over days.

The dense voxel map handles the same problem for *geometry* with a different tool
([Ch. 10](10_volumetric_mapping.md)).

---

## 6. Other approaches to lifelong mapping

* **Multiple timescales** [Biber05]: maintain several maps that forget at different rates, and
  pick the one that explains the current data best.
* **Experience-based navigation** [Churchill13]: instead of one map, store multiple
  "experiences" of the same place (day, night, before and after) and localize against whichever
  matches. Robust to appearance change, at the cost of memory.
* **Summary maps** [Muhlfellner16]: score landmarks by how useful they have been for
  localization over many sessions, and keep only the best.
* **Periodic dynamics (FreMEn)** [Krajnik17]: model each feature's presence as a sum of periodic
  components (daily or weekly patterns, such as doors open during working hours) and predict
  future states.
* **Memory management** [Labbe19]: RTAB-Map moves old locations between working and long-term
  memory to bound computation in large, long-running maps.

The persistence filter fits Kestrel because it is per-feature, has $O(1)$ cost, rests on
probability, and composes well with the others. Multiple experiences and periodic models are
natural future extensions.

---

## 6a. Prior knowledge: what can never be trusted (M12)

A persistence filter learns that a pallet has gone only **after** it has been seen missing.
Until then the pallet's points can still anchor a confident, wrong match. In a warehouse,
though, it is known **beforehand** what cannot be trusted. Two pieces of site knowledge remove
those points before they can do harm. The SLAM Handbook supports this kind of prior (§15.1.1.2):
a dynamic world is much easier when the system is told what is likely to move.

**The height band.** People, carts, forklifts and pallet stacks live near the floor. Racking,
walls, columns, ceilings and high signs do not. Only points with

$$
z_\text{floor} + h_\text{min} \;\le\; z \;\le\; z_\text{floor} + h_\text{max}
$$

may anchor a loop closure or a relocalization, or enter the stored map. The defaults are
$h_\text{min} = 1.83$ m (6 ft) and no upper limit. Set $h_\text{max}$ to drop structure above a
height, for example skylights whose appearance changes with the weather.
(`mapping.band_min_height_m`, `band_max_height_m`.)

Heights need a **gravity-aligned** map frame. Kestrel's is: the VIO estimates roll and pitch
from gravity, and the pose graph's attitude factors keep the map from tilting
([ch. 08](08_place_recognition_and_loop_closure.md) §6.2a). Height is then simply $z$ minus the
floor.

**Finding the floor.** On a robot the floor is known from the mount height (`mapping.floor_z`).
Otherwise it is estimated from the map's own 3-D points, or from the voxel map when one exists.
Take the height histogram (5 cm layers), and the busiest layer in the lower 40 % of the height
range. Walls spread evenly over many layers; a large ceiling sits high. Stereo noise smears the
floor into a slab several layers thick, so the estimate is the **median** of the samples in the
slab: the layers around the peak that still hold a quarter of it. On synthetic stereo
(σ = 2 cm) with 30 % clutter it lands within 1 mm. The voxel grid
([ch. 10](10_volumetric_mapping.md) §7) instead starts at the slab's **top**, because there
floor noise must not become an obstacle.

**Exclusion zones.** Some areas change all the time: a dock, a pallet staging area. A zone is a
named polygon in the map frame, with an optional height range. Points inside a zone are never
trusted, and changes detected there are flagged *expected* rather than reported as anomalies.
Zones live next to the map (`<map>.zones.yaml`).

**Proposing zones from data.** The voxel map records every change it confirms, so the map knows
where it changes. Over several sessions, `kestrel_zones propose` divides the floor into 0.5 m
cells and counts change events per cell per session. Cells that change often (≥ 2 events per
session) and repeatedly (in ≥ 2 sessions) are grouped into 8-connected regions, and each region
becomes the convex hull of its cells. A person reviews, names and edits the proposals; the tool
only suggests. In the synthetic test, a 3 m × 2 m area whose boxes are shuffled every session is
proposed after 2 sessions, while sparse false changes elsewhere never are.

**Where the filter acts, and where it does not (yet).** It decides which 3-D points may anchor
the PnP of loop closures and relocalizations, and which points are written to the stored map
(there they leave place recognition too). The VIO still tracks low features: short-term
tracking needs them, and a camera at robot height would starve without them. Place recognition
in the *running* session still scores all of its features. Both are roadmap items.

**The risk: is there enough above the band?** A camera at about 1 m looking straight ahead sees
little above 1.83 m in a low room. `tools/band_report.py` measures this per keyframe on any
recording (the share of 3-D points kept) and what the band costs in loops and accuracy. Check it
on your site first. If too little survives, tilt the camera up 10–20° or lower the band.

---

## 7. In Kestrel

| Concept | Where |
|---------|-------|
| `PersistenceFilter` (log-space recursion, exponential prior, per-observation likelihoods) | `kestrel/mapping/persistence_filter.hpp` |
| Visibility, depth (SGBM) occluded / seen-through / surface, guided ORB detection | `kestrel/mapping/persistence_observer.hpp` |
| When to observe (≤ 10 s after a verified loop/relocalization), pruning, stale keyframes, culling, `changed` | `LoopCloser::updatePersistence()`, `exportMap()` |
| Filter state, stale/changed flags, keypoint orientation/octave in the map file (v2) | `kestrel/map/keyframe_map.hpp` |
| Tests: recursion vs. closed form (1e-14), §3.3 tables; multi-day scenario (removed objects, occlusion, culling) | `test/test_persistence.cpp`, `test/test_lifelong.cpp` |
| Session chains on real data: false-prune rate, map size, relocalization | `tools/lifelong_report.py` (`docs/benchmarks.md`) |
| Parameters | `mapping.persistence_*`, `stale_keyframe_fraction`, `cull_*`, `changed_fraction` |

**Measured** in the synthetic multi-day scenario (`test_lifelong`):
* 89 % of a removed object's points are gone after 3 revisits, with most pruned at the second.
  The rest lie where stereo has no depth.
* 99.75 % of static points survive.
* A person standing in front: 1558 points recognized as occluded, none lost.
* Unchanged places add no features to the map on later days.

---

## 8. Pitfalls

* **Observation dependence.** The model assumes conditionally independent observations. Twenty
  consecutive frames at 30 Hz of the same view are *not* independent evidence. Update at most once
  per keyframe (or per time interval) per point.
* **Pose error looks like change.** If the current pose is off by 20 cm, projected points miss
  their surfaces and "disappear". Only update persistence when localization is confident
  (recently verified loop or relocalization).
* **Lighting changes** reduce descriptor matches (higher effective $P_M$). This is why the
  depth-based evidence of §4 matters, and why IR (with its own illumination) helps.
* **Over-trusting the prior.** A very long lifetime $\tau$ makes the map stubborn. A very short one
  deletes things during a lunch break. Tune it on recordings of your environment (record "before"
  and "after" bags with the capture tool).

---

## 9. Exercises

1. Derive the recursion of §3.1 from the definition of $p(Y_N)$, by checking how each $L_i$
   changes when $y_{N+1}$ is appended.
2. Implement the filter in 40 lines of Python in log space and reproduce the two tables of §3.3
   (exactly, without the "all misses at the same time" approximation).
3. Show that with $P_F = 0$ and $P_M = 0$ (perfect detector), a single miss drives the posterior to
   zero, and a single detection after a miss is impossible. Why do real detectors need non-zero
   $P_M, P_F$?
4. A door is open 9:00–17:00 and closed otherwise. What does the persistence filter conclude for
   features on the door after a week of observations at random times? What would FreMEn conclude?
