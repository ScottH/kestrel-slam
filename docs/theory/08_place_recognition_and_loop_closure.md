# 08 — Place Recognition and Loop Closure

> **Why this chapter exists.** Odometry drifts. Even excellent VIO accumulates a fraction of a
> percent of the distance travelled, plus an unbounded yaw error ([Ch. 06](06_sliding_window_vio.md) §6).
> **Loop closure** recognizes that the robot is back somewhere it has been, measures the
> relative pose to that earlier visit, and spreads the correction over the whole trajectory.
> The same machinery handles **relocalization** in a saved map and **merging** of separate
> sessions. A single false loop can destroy a map, so this chapter is as much about *rejecting*
> loops as about finding them.

Primary references: **[Sivic03]** (bag of words), **[Nister06]** (vocabulary tree),
**[GalvezLopez12]** (DBoW2), **[Rublee11]** (ORB), **[Lowe04]** (ratio test),
**[Kneip11]**, **[Lepetit09]** (P3P, EPnP), **[Qin18]** (4-DoF pose graph),
**[MurArtal15]**, **[Campos21]** (ORB-SLAM loop closing and Atlas), **[Grisetti10]** (graph SLAM).

---

## 1. Intuition

Recognizing a place is an *image retrieval* problem: given the current keyframe, find the most
similar past keyframe among thousands, in milliseconds. Comparing descriptors exhaustively is far
too slow. The bag-of-words idea, borrowed from text search, represents each image by a histogram of
"visual words". Retrieval then becomes a sparse vector comparison through an inverted index, just
as a search engine finds documents containing your query words. Retrieval only proposes
*candidates*, and **geometry** decides: a true revisit must admit a single rigid transform that
explains many feature matches.

---

## 2. Visual words and the vocabulary tree

**Descriptors.** At each keyframe Kestrel extracts ORB features [Rublee11]: FAST corners with a
256-bit rotated-BRIEF binary descriptor. These are compared by **Hamming distance** (bit
differences, a single `popcount`).

**Vocabulary.** Offline, cluster a large set of descriptors from training images. Each cluster
centre is a *word*. A flat vocabulary of $10^6$ words would make quantization slow, so use a
**hierarchical k-means tree** [Nister06]: cluster into $k$ groups, recursively cluster each
group, and repeat to depth $L$. The leaves are the words ($k^L$ of them, e.g. $10^6$ for
$k = 10$, $L = 6$). Quantizing a descriptor costs only $kL$ distance computations, by descending
the tree.

**Binary descriptors and k-majority.** The mean of binary vectors is not binary. DBoW2
[GalvezLopez12] uses **k-majority**: each bit of a cluster centre is the majority vote of that
bit across its members. This is the binary analogue of the mean under Hamming distance.

Kestrel ships its own vocabulary **trainer** rather than ORB-SLAM's vocabulary file, which is
GPL-licensed (see DEV_PLAN risks). Train on images similar to your deployment (indoor IR images
for indoor robots) for best results.

---

## 3. Scoring images: tf–idf and the L1 score

An image becomes a sparse vector $\mathbf{v}$ with one entry per word that occurs in it:

$$
v_w = \underbrace{\frac{n_{w}}{n}}_{\text{term frequency}}\cdot\underbrace{\log\frac{N}{N_w}}_{\text{inverse document frequency}},
$$

where $n_w$ is the number of features in this image quantized to word $w$, $n$ the total number
of features in the image, $N$ the number of training images, and $N_w$ the number of training
images containing $w$. Words that occur everywhere (e.g. corners of ceiling lights) get low
weight, while distinctive words get high weight.

The DBoW2 similarity between two L1-normalized vectors is

$$
s(\mathbf{v}_1, \mathbf{v}_2) = 1 - \frac12\left\|\frac{\mathbf{v}_1}{\|\mathbf{v}_1\|_1} - \frac{\mathbf{v}_2}{\|\mathbf{v}_2\|_1}\right\|_1\ \in [0, 1],
$$

which can be computed by touching only the words present in both images.

**Normalizing the score.** Absolute scores vary a lot between environments: a feature-rich
office scores higher than a bare corridor. DBoW2 normalizes by the score of the current image
against its *own recent past*, which is the best a true match could reasonably score:

$$
\eta(\mathbf{v}_t, \mathbf{v}_j) = \frac{s(\mathbf{v}_t, \mathbf{v}_j)}{s(\mathbf{v}_t, \mathbf{v}_{t-\Delta t})}.
$$

### 3.1 The inverted index

For every word, keep a list of the keyframes that contain it. A query visits only the lists of
its own words, accumulating scores per candidate keyframe. That way the cost grows with the
number of *relevant* keyframes, not all of them. A **direct index** (per keyframe: features
grouped by tree node at some level) also speeds up the feature matching in §5, because only
features under the same node need comparing.

---

## 4. From candidates to hypotheses

1. **Exclude the recent past.** The immediately preceding keyframes trivially look similar. Skip
   the last `exclude_recent_keyframes`, and only within the *same* sequence: a loaded map is never
   "recent".
2. **Threshold.** Keep candidates with score above `min_bow_score` (or $\eta$ above a threshold).
3. **Group into islands.** Consecutive keyframes in the database that match together are summed
   into an "island" score, so the best *place* wins rather than a single lucky keyframe.
4. **Temporal consistency.** Require the same island to be the winner for
   `temporal_consistency` consecutive queries. One-off coincidences rarely persist.

---

## 5. Geometric verification

A candidate is accepted only if geometry agrees:

1. **Match descriptors** between the current keyframe (2-D keypoints) and the candidate (keypoints
   with **3-D positions** from stereo triangulation, in the candidate's camera frame). Use the
   ratio test [Lowe04]: keep a match only if its best distance is clearly better than the second
   best.
2. **PnP-RANSAC.** Estimate the current camera pose relative to the candidate's 3-D points with a
   minimal **P3P** solver [Kneip11] inside RANSAC (35 iterations suffice for 50% inliers at 99%
   confidence, see [Ch. 04](04_feature_tracking.md) §5). Refine on the inliers with EPnP
   [Lepetit09] plus nonlinear refinement.
3. **Accept** only if the number of inliers is at least `min_inliers` (default 25) and the inlier
   ratio is reasonable.

Stereo is a real advantage here. The candidate keyframe's points have **metric 3-D positions**,
so PnP returns a metric relative pose directly, with no scale ambiguity as in monocular systems.

The output is a **loop edge** $\tilde{\mathbf{T}}_{B_mB_c}$, the relative pose between the matched
keyframe $m$ and the current keyframe $c$.

---

## 6. The 4-DoF pose graph

### 6.1 Why only 4 degrees of freedom?

VIO estimates roll and pitch against gravity: they are observable and accurate. Only **x, y, z
and yaw** drift ([Ch. 06](06_sliding_window_vio.md) §6). A loop correction should therefore
change only those four. Optimizing full 6-DoF poses would let a noisy loop edge tilt parts of the
map away from gravity, which is wrong, and it would conflict with the VIO [Qin18].

### 6.2 Nodes, edges, residuals

Each keyframe $i$ is a node with variables $(\mathbf{p}_i, \psi_i)$, position and yaw. Its roll
$\hat\theta_i$ and pitch $\hat\phi_i$ stay fixed at their VIO values. There are two kinds of
edges:

* **sequential edges** between neighbouring keyframes (the VIO's relative motion, very accurate
  over short spans),
* **loop edges** from §5.

For an edge $(i, j)$ with measured relative translation $\hat{\mathbf{p}}_{ij}$ (expressed in
frame $i$) and relative yaw $\hat\psi_{ij}$:

$$
\mathbf{r}_{ij} = \begin{pmatrix}
\mathbf{R}(\psi_i, \hat\theta_i, \hat\phi_i)^\top(\mathbf{p}_j - \mathbf{p}_i) - \hat{\mathbf{p}}_{ij}\\[2pt]
\mathrm{wrap}(\psi_j - \psi_i - \hat\psi_{ij})
\end{pmatrix}\in\mathbb{R}^4,
$$

where $\mathrm{wrap}$ maps an angle to $(-\pi, \pi]$. Loop edges get a robust kernel (Huber or
Cauchy), so that a wrong loop that slipped through verification is down-weighted rather than
obeyed. The oldest keyframe of the reference sequence is held fixed (gauge,
[Ch. 05](05_nonlinear_least_squares.md) §7).

### 6.2a How Kestrel does it: a 6-DoF graph with attitude factors

Kestrel's graph uses full `Pose3` nodes, which GTSAM handles directly, and keeps the 4-DoF
behaviour with one extra factor per keyframe. **GTSAM's `Pose3AttitudeFactor`** holds the
direction of gravity in the body frame to the VIO's, with σ = 0.005 rad
(`loop_closure.attitude_sigma`). Loops can then move positions and yaw, the four drifting
dimensions, but cannot tilt the map.

This was not hypothetical. Without the factor, EuRoC MH_02's pose graph was **tilted**: aligned
by SE(3), its ATE looked like a fine 2.6 cm, because the SE(3) alignment rotates roll and pitch
away. Aligned by yaw and translation only (4-DoF, the fair alignment for VIO), the SLAM result
was **10.3 cm, worse than the odometry's 4.9 cm**. With attitude factors it is 3.7 cm. Over 12
sequences × 3 start frames, the mean 4-DoF SLAM ATE drops from 4.5 to 3.4 cm.

### 6.2b Loop edges with an honest covariance

A loop edge's covariance decides how hard the loop pulls, and whether the χ² check (§8) can tell
a bad loop from a good one. Kestrel computes it from the PnP solution itself
(`LoopCloser::verify`):

$$
\Lambda = \sum_{i \in \text{inliers}} \mathbf{J}_i^\top \left(\sigma_{px}^2 \mathbf{I} +
\mathbf{J}_{p,i}\,\Sigma_{p,i}\,\mathbf{J}_{p,i}^\top\right)^{-1} \mathbf{J}_i,
\qquad \Sigma_{p,i} = \sigma_{z,i}^2\, \mathbf{r}_i \mathbf{r}_i^\top,\quad
\sigma_{z,i} = \frac{z_i^2\, \sigma_d}{f\,b},
$$

where $\mathbf{J}_i$ is the reprojection Jacobian with respect to the query camera's pose, and
$\Sigma_{p,i}$ the stereo depth uncertainty of the matched 3-D point along its ray
$\mathbf{r}_i$. A loop resting on few or distant points is therefore uncertain. $\Lambda^{-1}$
is moved from the camera to the body frame with the adjoint of body ← camera. A floor
(0.005 m / 0.002 rad) and a term growing with the loop's length are added:
$\sigma^2 \mathrel{+}= (0.02\,d)^2$.

**Checked against ground truth.** `loops.txt` now holds each loop's predicted σ, and
`analyze_loops.py` reports the share of loops whose real error lies within 3.37σ (99 % for a
consistent 3-D Gaussian). On 2950 loops the per-point model alone was about right in shape,
larger for fewer inliers and for longer loops. It was too small, though, by a factor that grew
with the loop's length (median |e|/σ 1.8 → 3.0 from < 0.5 m to 2–5 m): the signature of a small
scale or calibration error. Fitting that term (2 % of the length, no global scale) gives a
median |e|/σ of 1.53, against 1.54 for a perfectly consistent model.

**Uncertain loops are not used.** With an honest σ the imprecise loops stand out. 25 of the 30
loops that were off by more than 0.2 m had a predicted σ above 4 cm, while 96 % of the correct
loops are below it. Loops above `loop_max_sigma_trans` (4 cm) are dropped; they would add little
information anyway.

### 6.3 Publishing the correction

The VIO keeps running in its own drifting **odom** frame and never jumps. That is essential for
control: a robot's velocity controller must not see a teleport. After optimization, the
correction is published as a single transform

$$
\mathbf{T}_{\text{map,odom}} = \mathbf{T}^{\text{corrected}}_{WB_{\text{last}}}\left(\mathbf{T}^{\text{VIO}}_{WB_{\text{last}}}\right)^{-1},
$$

which gives exactly the ROS REP-105 frame tree **map → odom → base_link**. Nav2 plans in `map`
and tracks in `odom`.

---

## 7. Sequences, relocalization and map merging

A **sequence** is one continuous run of VIO with one world (odom) frame. Many systems start a
new sequence whenever tracking fails. Kestrel's estimator instead restarts *in the same odom
frame* from the IMU prediction ([Ch. 06](06_sliding_window_vio.md)), so within one run there is
only one sequence. Any drift a failure leaves is an ordinary loop-closure problem. A new,
unrelated frame appears when a **session** starts in a **saved map**.

* **Same-session loop:** add the edge and optimize (§6).
* **Cross-session loop:** the two sessions have unrelated frames. A verified match gives the
  relative pose of two keyframes, and with it the whole transform between the frames:

  $$
  T_{\text{map}\leftarrow\text{odom}} \;=\; T_{\text{map}\leftarrow\text{match}}\;
  T_{\text{match}\leftarrow\text{query}}\;T_{\text{odom}\leftarrow\text{query}}^{-1}.
  $$

  The new session is moved rigidly into the map's frame, and both are optimized jointly. This is
  **relocalization**. VINS-Fusion's map merging and ORB-SLAM3's Atlas [Campos21] work the same
  way.
* **Before the first cross-session match**, the live session has no known relation to the map.
  Kestrel then publishes odometry only, and reports "not localized" instead of guessing.

### 7.1 Relocalizing safely

A false loop bends the map. A false relocalization is worse: the robot believes, with full
confidence, that it is somewhere else. Kestrel therefore accepts a relocalization only when
**two verified matches from different keyframes agree** on $T_{\text{map}\leftarrow\text{odom}}$
(within 0.3 m and 3°, `loop_closure.reloc_agreement_*`), and that are **at least 1 s apart**
(`reloc_min_separation_s`), so the agreement also checks the odometry between them. Two
matches 0.1 s apart see nearly the same image and agree almost automatically: on TUM-VI room5
started mid-motion, with the VIO still unconverged and tilted, that accepted a
relocalization 15° off. The fixed map then rejected every later, correct loop (168 of them). Each match has already passed the
normalized BoW score and ≥ 80 PnP inliers. Two wrong matches agreeing on the same transform by
chance is very unlikely, because a wrong match puts the robot somewhere random. Requiring that
agreement replaces the temporal-consistency check of §4 during relocalization.

### 7.2 Joining the map without re-linearizing from scratch

Until relocalization, the session's keyframes are kept *outside* the pose graph, with their
odometry edges on hold. When the two matches agree, all of them are inserted at once, already
transformed by $T_{\text{map}\leftarrow\text{odom}}$, together with their odometry edges and the
two loop edges. The alternative would be to anchor the session somewhere in the same graph and
let a loop edge pull it over. iSAM2 cannot reset a variable's linearization point, so it would
start from an arbitrarily wrong guess (any yaw, many metres off). Inserting at the right place
avoids that.

### 7.3 Fixed map or refined map

A loaded map can be held **fixed** (every keyframe pinned by a tight prior, `mapping.fix_loaded_map`,
the default) or allowed to move. Fixed means "localize in the reference map". This is what a
robot operating for weeks against a surveyed map wants (roadmap M12), and it keeps one session's
errors from deforming the reference. Not fixed means a later session's loops also refine the
old map: multi-session mapping. The saved file keeps the pose-graph edges either way, so both
modes are possible from the same map.

### 7.4 What a map file holds

`kestrel/map/keyframe_map.hpp`. Per keyframe: session, time, optimized pose, ORB descriptors,
rectified keypoints and stereo 3D points (camera frame). Per edge: endpoints, relative pose,
noise, and whether it is odometry or a loop. Also sessions, camera and vocabulary metadata, and
a format version. The bag-of-words vectors are *not* stored. They are recomputed from the
descriptors at load time, so a map never goes stale against its database. The format is OpenCV
`FileStorage` (gzip YAML, arrays in base64), which round-trips bit-exactly.

## 8. Precision versus recall

A place-recognition system can be judged by:

* **Precision:** of the loops accepted, how many are correct?
* **Recall:** of the true revisits, how many were detected?

They trade off against each other through every threshold above. In SLAM the costs are wildly
asymmetric. A missed loop leaves some drift for a while longer. **A false loop** welds two
different places together, and the optimized map is then wrong *everywhere*. Robust kernels on
loop edges reduce the damage but do not eliminate it. Kestrel's acceptance criterion
for M5 is therefore **zero false loops** on the benchmark set, at whatever recall that allows.
Layered checks (score, island, temporal consistency, ratio test, PnP inliers, robust pose graph)
each remove a different kind of false positive.

Learned alternatives (global descriptors like NetVLAD [Arandjelovic16]; learned local features
and matchers like SuperPoint [DeTone18] with SuperGlue [Sarlin20] or LightGlue
[Lindenberger23]) are much more robust to lighting and viewpoint change. They are candidates for
the optional GPU plug-ins listed in the DEV_PLAN.

---

## 9. In Kestrel

Libraries: **FBoW** (vocabulary tree, BoW transform), **OpenCV** (ORB, matching, PnP-RANSAC),
**GTSAM** (iSAM2 pose graph). Kestrel adds the policy and the glue.

| Concept | Where |
|---------|-------|
| Pluggable place recognition (interface) with an FBoW backend + inverted index | `kestrel/loop/place_recognizer.hpp` (M5) |
| Vocabulary training (k-means tree, k = 10, L = 5) | `apps/train_vocabulary.cpp`; recipe: train on EuRoC MH_01+MH_02, evaluate on TUM-VI |
| ORB on keyframes, sub-pixel stereo depth (cornerSubPix + LK on the matched row) | `LoopCloser::describe()` (M5) |
| Normalized BoW score, recent-past exclusion, temporal consistency | `LoopCloser::process()` (M5) |
| Verification: ratio-tested descriptor matches + EPnP-RANSAC + LM refinement | `LoopCloser::verify()` (M5) |
| Pose graph (iSAM2, 6-DoF), Gaussian loop edges, `T_map_odom` | `LoopCloser::addLoopConstraint()`, `optimize()` (M5) |
| Attitude factors (roll/pitch held to gravity) | `LoopCloser::addAttitude()` (M10) |
| Loop covariance from PnP + depth uncertainty + length term; σ cap | `LoopCloser::verify()`, `loopNoise()` (M10) |
| Loop covariance check against ground truth | `tools/analyze_loops.py` (`loops_within_3sigma`) |
| Odometry + loop closure with REP-105 frames (map → odom → body) | `kestrel/slam_system.hpp` (M5) |
| Loop audit against ground truth | `tools/analyze_loops.py` |
| Map file (keyframes, descriptors, 3D points, pose graph), versioned | `kestrel/map/keyframe_map.hpp` (M6) |
| Load map (fixed or refinable), relocalization by two agreeing matches, joining the map | `LoopCloser::loadMap()`, `tryRelocalize()` (M6) |
| Save/load in the system; `localized` flag; `run_vio --save-map / --load-map` | `kestrel/slam_system.hpp` (M6) |
| Cross-session consistency report | `tools/relocalization_report.py` (M6) |
| Parameters | `loop_closure:` section of the config |

> **Lessons from M5 (measured on TUM-VI room2).**
> 1. *Robust kernels on loop edges can hide the loops you need most.* With a Cauchy kernel at
>    σ = 5 cm, a genuine loop after 0.77 m of drift was a 15σ "outlier" and was ignored. Kestrel
>    uses Gaussian loop edges and relies on verification to keep wrong loops out.
> 2. *So verification must be strict.* Auditing every loop against ground truth showed that all
>    wrong loops had 29–46 PnP inliers, while good loops had a median of 262. Requiring 80 inliers
>    removed every wrong loop and took room2 from 18.3 cm (odometry) to 2.0 cm ATE.
> 3. *Sub-pixel stereo matters.* Integer ORB keypoints gave 3.5 cm / 0.6° loop-pose errors on
>    synthetic data; sub-pixel refinement gave 2 mm / 0.04°.
> 4. *A consistency check is only as good as the graph is stiff.* After optimization, a loop
>    whose edge keeps a large chi² disagrees with everything else and is removed. With loose
>    odometry edges (1 cm / 0.3° per keyframe) the graph simply bent to fit imprecise loops and
>    nothing was ever rejected. Odometry edges that match the VIO's real short-term accuracy
>    (2 mm / 0.06°) made those loops stand out: MH_01's online ATE went from 8.7 to 5.0 cm.
> 5. *Measure what the alignment cannot hide* (M10). A 6-DoF graph tilted MH_02; only the
>    4-DoF-aligned ATE showed it. Attitude factors fixed it (§6.2a).
> 6. *Check a covariance against the truth before trusting it* (M10). The first PnP covariance
>    was overconfident: 70 % of loops within 3σ instead of 99 %, and more imprecise loops got
>    accepted. Fitting the missing length term against ground truth, then dropping loops whose
>    σ says they are uncertain, made it consistent (median |e|/σ 1.53) and cut the loops off by
>    > 0.2 m from 1.7 to 0.7 per 12-sequence run (§6.2b).

---

## 10. Pitfalls

* **Perceptual aliasing:** identical corridors, shelving rows and office cubicles. Expect high
  BoW scores for *different* places, and lean on geometry and temporal consistency.
* **Vocabulary mismatch:** a vocabulary trained on outdoor RGB images works poorly on indoor IR
  images. Retrain.
* **Points without depth** in the candidate keyframe cannot be used for PnP. Keep enough stereo
  points per keyframe.
* **Correcting roll/pitch** with loop closures (6-DoF graph on VIO). It tilts the map.
* **Blocking tracking** while optimizing a large pose graph. Run it in a separate thread and only
  swap in the result.

---

## 11. Exercises

1. Compute the tf–idf vectors and the L1 score for two toy images over a 5-word vocabulary with
   word counts $(2,0,1,0,3)$ and $(1,1,0,0,3)$, and document frequencies $N_w = (50, 5, 80, 2, 10)$
   out of $N = 100$.
2. Show that the 4-DoF residual of §6.2 is invariant to a global translation and a global yaw
   rotation applied to all nodes.
3. A database of 5000 keyframes, 1000 features each, vocabulary $10^6$ words: estimate the
   average inverted-list length and the cost of one query.
4. Design a test for "zero false loops": what data would you use, and how would you label
   ground-truth revisits?
