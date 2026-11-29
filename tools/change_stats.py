#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Diagnostics for change events (M8): what are they? (cluster sizes, type, range from camera)

    tools/change_stats.py <run_dir> [--voxel 0.05]

Reads changes.txt and keyframes_map.tum of a run_vio output. Prints how many events are appeared /
disappeared, the distribution of cluster sizes (connected within 1.5 voxels), and the distance of
each event from the nearest keyframe position (a proxy for the measurement range: stereo depth
error grows with range², so false changes from depth noise sit far away).
"""

import argparse
import pathlib
import sys

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dir', type=pathlib.Path)
    ap.add_argument('--voxel', type=float, default=0.05)
    a = ap.parse_args()
    rows = [l.split() for l in (a.run_dir / 'changes.txt').read_text().splitlines()
            if l and not l.startswith('#')]
    if not rows:
        print('no change events')
        return 0
    ev = np.array([[float(x) for x in r[1:5]] for r in rows])
    xyz, appeared = ev[:, :3], ev[:, 3] > 0.5
    print(f'{len(ev)} events: {appeared.sum()} appeared, {(~appeared).sum()} disappeared')
    pairs = cKDTree(xyz).query_pairs(1.5 * a.voxel, output_type='ndarray')
    g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(ev),) * 2)
    _, labels = connected_components(g, directed=False)
    sizes = np.bincount(labels)
    for lo, hi in ((1, 4), (5, 19), (20, 49), (50, 199), (200, 10 ** 9)):
        sel = (sizes >= lo) & (sizes <= hi)
        print(f'clusters of {lo}-{hi if hi < 1e8 else "∞"} voxels: {sel.sum()} '
              f'({sizes[sel].sum()} events)')
    for c in np.unique(labels[np.isin(labels, np.where(sizes >= 5)[0])]):
        m = labels == c
        print(f"region {c}: {m.sum()} voxels, {appeared[m].sum()} appeared / {(~appeared[m]).sum()} disappeared, "
              f"centre ({xyz[m, 0].mean():.2f}, {xyz[m, 1].mean():.2f}, {xyz[m, 2].mean():.2f}), "
              f"extent {np.ptp(xyz[m], axis=0).round(2)} m, t {ev[m, 0].min() if False else 0:.0f}")
    kf = np.loadtxt(a.run_dir / "keyframes_map.tum", usecols=(1, 2, 3))
    d, _ = cKDTree(kf).query(xyz)
    for name, m in (('appeared', appeared), ('disappeared', ~appeared)):
        if m.any():
            q = np.percentile(d[m], [10, 50, 90])
            print(f'{name}: distance from nearest keyframe p10 {q[0]:.2f} / median {q[1]:.2f} / '
                  f'p90 {q[2]:.2f} m')
    return 0


if __name__ == '__main__':
    sys.exit(main())
