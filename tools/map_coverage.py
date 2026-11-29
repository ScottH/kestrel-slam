#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""When does a query session first see a place the map has seen? (relocalization diagnostics)

    tools/map_coverage.py <map_run_dir> <query_run_dir> [--distance 1.5] [--angle 30]

Uses ground truth only: the map session's keyframes (keyframes_map.tum, aligned to its ground
truth) and the query's ground-truth trajectory. A query pose is "covered" when some map keyframe
is within `distance` metres with optical axes within `angle` degrees — roughly, when the two
cameras could see the same things. Relocalization cannot happen before the first covered pose, so
this tells "the relocalizer is slow" apart from "the robot was somewhere the map has never been".
The camera's optical axis is taken as the body z axis (true for EuRoC's cam0 up to a few degrees).
"""

import argparse
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import regression_report  # noqa: E402,F401  (re-launches under the evo virtualenv)
from evo.core import sync  # noqa: E402
from evo.tools import file_interface  # noqa: E402


def camera_axes(traj, R_body_cam):
    return np.array([R[:3, :3] @ R_body_cam[:, 2] for R in traj.poses_se3])


def first_covered(map_dir, query_dir, distance=1.5, angle=30.0):
    """Seconds from the query's first ground-truth pose to its first covered pose (None: never)."""
    import yaml
    map_dir, query_dir = pathlib.Path(map_dir), pathlib.Path(query_dir)
    gt_m = file_interface.read_tum_trajectory_file(str(map_dir / 'groundtruth.tum'))
    kf = file_interface.read_tum_trajectory_file(str(map_dir / 'keyframes_map.tum'))
    gt_m, kf = sync.associate_trajectories(gt_m, kf, max_diff=0.01)
    kf.align(gt_m, correct_scale=False)
    query = file_interface.read_tum_trajectory_file(str(query_dir / 'groundtruth.tum'))
    cfg = yaml.safe_load((query_dir / 'config.yaml').read_text())
    R_body_cam = np.array(cfg['camera']['T_imu_left'], dtype=float).reshape(4, 4)[:3, :3]
    kp, ka = kf.positions_xyz, camera_axes(kf, R_body_cam)
    qp, qa = query.positions_xyz, camera_axes(query, R_body_cam)
    cos_max = np.cos(np.radians(angle))
    for i in range(0, len(qp), 5):  # every 5th ground-truth pose (200 Hz → 40 Hz) is plenty
        ok = (np.linalg.norm(kp - qp[i], axis=1) < distance) & (ka @ qa[i] > cos_max)
        if ok.any():
            return query.timestamps[i] - query.timestamps[0]
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('map_dir', type=pathlib.Path)
    ap.add_argument('query_dir', type=pathlib.Path)
    ap.add_argument('--distance', type=float, default=1.5)
    ap.add_argument('--angle', type=float, default=30.0)
    args = ap.parse_args()

    first = first_covered(args.map_dir, args.query_dir, args.distance, args.angle)
    print(f'first covered pose at {first:.1f} s' if first is not None else 'never covered')
    return 0


if __name__ == '__main__':
    sys.exit(main())
