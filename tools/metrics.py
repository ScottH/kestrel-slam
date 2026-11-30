#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Metrics beyond SE(3)-aligned ATE (M10; SLAM Handbook §II.3 and §18.8).

    tools/metrics.py <run_dir>          # prints the metrics of one run_vio output folder

Used by tools/regression_report.py. Every metric is defined here, once:

ATE 4-DoF   RMSE after aligning only yaw + translation. A visual-inertial estimate knows roll and
            pitch from gravity, so SE(3) alignment (which also rotates roll/pitch) hides tilt
            errors; 4-DoF is the fair alignment for VIO [Zhang & Scaramuzza 2018].
Drift       RPE over 1, 5 and 10 m of travel, all pairs: translation error in % of the distance and
            rotation error in degrees per metre (KITTI-style). Independent of the alignment.
Tracking    % of frames that produced a pose (the rest: before initialization, or dropped).
Loop recall Ground truth decides when the camera truly REVISITS a place: a keyframe within 1 m and
            30° of a keyframe more than `exclude_recent_s` (20 s) earlier. Recall = revisit
            keyframes that received a verified loop / all revisit keyframes. Revisit EPISODES
            (revisit keyframes less than 2 s apart) tell whether a return was noticed at all.
            Precision = loops within 0.2 m / 5° of ground truth (tools/analyze_loops.py).
"""

import json
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from analyze_loops import audit, pose  # noqa: E402

REVISIT_DISTANCE_M = 1.0
REVISIT_ANGLE_DEG = 30.0
EXCLUDE_RECENT_S = 20.0
EPISODE_GAP_S = 2.0
RPE_LENGTHS_M = (1.0, 5.0, 10.0)


def read_tum(path):
    path = pathlib.Path(path)
    if not path.exists() or path.stat().st_size == 0:
        return None
    a = np.loadtxt(path, ndmin=2)
    return a if a.size else None


def associate(gt, est, max_diff=0.01):
    """Pairs each estimate with the nearest ground-truth sample (≤ max_diff s)."""
    idx = np.searchsorted(gt[:, 0], est[:, 0])
    idx = np.clip(idx, 1, len(gt) - 1)
    left, right = gt[idx - 1, 0], gt[idx, 0]
    idx = np.where(np.abs(est[:, 0] - left) < np.abs(est[:, 0] - right), idx - 1, idx)
    keep = np.abs(gt[idx, 0] - est[:, 0]) <= max_diff
    return gt[idx[keep]], est[keep]


def ate_4dof(gt, est):
    """ATE RMSE [m] after the best yaw rotation + translation (closed form)."""
    g, e = associate(gt, est)
    if len(e) < 3:
        return None
    pg, pe = g[:, 1:4], e[:, 1:4]
    cg, ce = pg.mean(axis=0), pe.mean(axis=0)
    a, b = pe - ce, pg - cg
    yaw = math.atan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]),
                     np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1]))
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    aligned = (R @ a.T).T + cg
    return float(np.sqrt(np.mean(np.sum((aligned - pg) ** 2, axis=1))))


def drift(gt, est, lengths=RPE_LENGTHS_M):
    """{length: (translation % of length, rotation °/m)} over all pairs that far apart."""
    g, e = associate(gt, est)
    if len(e) < 2:
        return {}
    Tg = [pose(r[1:8]) for r in g]
    Te = [pose(r[1:8]) for r in e]
    dist = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(g[:, 1:4], axis=0), axis=1))])
    out = {}
    for length in lengths:
        trans, rot = [], []
        j = 0
        for i in range(len(g)):
            while j < len(g) and dist[j] - dist[i] < length:
                j += 1
            if j >= len(g):
                break
            dg = np.linalg.inv(Tg[i]) @ Tg[j]
            de = np.linalg.inv(Te[i]) @ Te[j]
            err = np.linalg.inv(dg) @ de
            trans.append(np.linalg.norm(err[:3, 3]))
            rot.append(math.degrees(math.acos(np.clip((np.trace(err[:3, :3]) - 1) / 2, -1, 1))))
        if trans:
            out[length] = (100.0 * float(np.sqrt(np.mean(np.square(trans)))) / length,
                           float(np.sqrt(np.mean(np.square(rot)))) / length)
    return out


def loop_recall(run_dir, exclude_recent_s=EXCLUDE_RECENT_S):
    """Revisits by ground truth vs. verified loops (keyframe level and per episode)."""
    run_dir = pathlib.Path(run_dir)
    gt, kfs = read_tum(run_dir / 'groundtruth.tum'), read_tum(run_dir / 'keyframes.tum')
    if gt is None or kfs is None:
        return None
    g, k = associate(gt, kfs, max_diff=0.02)
    if len(k) < 2:
        return None
    T = [pose(r[1:8]) for r in g]
    P = g[:, 1:4]
    t = k[:, 0]
    revisit = np.zeros(len(k), dtype=bool)
    for i in range(len(k)):
        earlier = np.nonzero(t < t[i] - exclude_recent_s)[0]
        if not len(earlier):
            continue
        near = earlier[np.linalg.norm(P[earlier] - P[i], axis=1) < REVISIT_DISTANCE_M]
        for j in near:
            R = T[j][:3, :3].T @ T[i][:3, :3]
            if math.degrees(math.acos(np.clip((np.trace(R) - 1) / 2, -1, 1))) < REVISIT_ANGLE_DEG:
                revisit[i] = True
                break
    loops = read_tum(run_dir / 'loops.txt')  # same column layout start: t_query first
    loop_t = loops[:, 0] if loops is not None else np.array([])
    has_loop = np.array([np.any(np.abs(loop_t - ti) < 1e-3) for ti in t])
    n_rev = int(revisit.sum())
    # Episodes: runs of revisit keyframes with gaps < EPISODE_GAP_S.
    episodes, detected = 0, 0
    current = None
    for i in np.nonzero(revisit)[0]:
        if current is None or t[i] - t[current[-1]] > EPISODE_GAP_S:
            if current is not None:
                detected += bool(any(has_loop[c] for c in current))
            episodes += 1
            current = [i]
        else:
            current.append(i)
    if current is not None:
        detected += bool(any(has_loop[c] for c in current))
    return {
        'revisit_keyframes': n_rev,
        'recall': (float(np.sum(revisit & has_loop)) / n_rev) if n_rev else None,
        'episodes': episodes,
        'episode_recall': (detected / episodes) if episodes else None,
    }


def run_metrics(run_dir):
    """Every metric of one run_vio output folder (None where not computable)."""
    run_dir = pathlib.Path(run_dir)
    stats_file = run_dir / 'run_stats.json'
    stats = json.loads(stats_file.read_text()) if stats_file.exists() else {}
    gt = read_tum(run_dir / 'groundtruth.tum')
    est = read_tum(run_dir / 'estimate.tum')
    final = read_tum(run_dir / 'keyframes_map.tum')
    m = {}
    frames = stats.get('frames')
    m['tracking_percent'] = (100.0 * (0 if est is None else len(est)) / frames) if frames else None
    m['first_estimate_after_s'] = stats.get('first_estimate_after_s')
    if gt is not None and est is not None:
        m['ate4_vio_m'] = ate_4dof(gt, est)
        d = drift(gt, est)
        for length, (trans, rot) in d.items():
            m[f'drift_{int(length)}m_percent'] = trans
            m[f'drift_{int(length)}m_deg_per_m'] = rot
    if gt is not None and final is not None:
        m['ate4_slam_final_m'] = ate_4dof(gt, final)
    loops = audit(run_dir)
    if loops and loops['checked']:
        m['loop_precision'] = 1.0 - loops['wrong'] / loops['checked']
        m['loop_within_3sigma'] = loops.get('loops_within_3sigma')
        good = [r for r in loops['rows'] if r not in loops['wrong_rows']]
        m['loop_error_median_m'] = float(np.median([r['translation_error_m'] for r in good])) \
            if good else None
    rec = loop_recall(run_dir)
    if rec:
        m['loop_recall'] = rec['recall']
        m['loop_episode_recall'] = rec['episode_recall']
        m['revisit_episodes'] = rec['episodes']
        p, r = m.get('loop_precision'), rec['recall']
        m['loop_f1'] = (2 * p * r / (p + r)) if p and r else None
    for key in ('frame_ms_p99', 'frame_ms_max', 'solve_ms_p99', 'rss_peak_mb',
                'rss_growth_mb_per_min'):
        m[key] = stats.get(key)
    return m


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    for key, value in run_metrics(sys.argv[1]).items():
        print(f'{key:28s} {value if value is None else round(value, 4)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
