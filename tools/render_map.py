#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Picture of a run's dense map (M8): the Nav2 grid and the voxels from above, with the trajectory.

    tools/render_map.py <run_dir> [--out map.png]

Reads grid.pgm / grid.yaml (map_server format), voxels.ply and keyframes_map.tum written by run_vio,
and renders two panels: left the 2-D occupancy grid exactly as Nav2 would load it (white free,
black occupied, grey unknown), right the occupied voxels seen from above coloured by height
above the floor, with the loop-corrected keyframe path. For reports and pull requests; live
inspection is in Foxglove (docs/visualization.md).
"""

import argparse
import pathlib
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402


def read_pgm(path):
    data = path.read_bytes()
    end, fields = 0, []
    while len(fields) < 4:  # P5, width, height, maxval
        line_end = data.index(b'\n', end)
        fields += data[end:line_end].split()
        end = line_end + 1
    w, h = int(fields[1]), int(fields[2])
    return np.frombuffer(data[end:end + w * h], dtype=np.uint8).reshape(h, w)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dir', type=pathlib.Path)
    ap.add_argument('--out', type=pathlib.Path)
    a = ap.parse_args()
    grid = read_pgm(a.run_dir / 'grid.pgm')
    meta = yaml.safe_load((a.run_dir / 'grid.yaml').read_text())
    res, (ox, oy, _) = float(meta['resolution']), meta['origin']
    extent = [ox, ox + grid.shape[1] * res, oy, oy + grid.shape[0] * res]
    with open(a.run_dir / 'voxels.ply') as f:
        for line in f:
            if line.strip() == 'end_header':
                break
        vox = np.loadtxt(f).reshape(-1, 3)
    path = np.loadtxt(a.run_dir / 'keyframes_map.tum', usecols=(1, 2, 3)).reshape(-1, 3)
    floor = np.percentile(vox[:, 2], 2) if len(vox) else 0.0

    fig, axes = plt.subplots(1, 2, figsize=(13, 6.2), constrained_layout=True)
    axes[0].imshow(grid, cmap='gray', vmin=0, vmax=255, extent=extent, origin='upper')
    axes[0].plot(path[:, 0], path[:, 1], color='#1f77b4', lw=1.2, label='keyframe path')
    axes[0].set_title(f'2-D occupancy grid for Nav2 ({res * 100:.0f} cm cells)')
    order = np.argsort(vox[:, 2])  # draw low voxels first, so the view from above is right
    sc = axes[1].scatter(vox[order, 0], vox[order, 1], c=vox[order, 2] - floor, s=0.4,
                         cmap='turbo', vmin=0, vmax=2.5, marker='s', linewidths=0)
    axes[1].plot(path[:, 0], path[:, 1], color='black', lw=1.0, label='keyframe path')
    axes[1].set_title(f'{len(vox)} occupied voxels from above (colour: height above floor)')
    fig.colorbar(sc, ax=axes[1], label='height above floor [m]', shrink=0.8)
    for ax in axes:
        ax.set_aspect('equal')
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        ax.legend(loc='lower right', fontsize=8)
    out = a.out or a.run_dir / 'map.png'
    fig.savefig(out, dpi=110)
    print(out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
