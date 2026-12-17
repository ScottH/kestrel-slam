#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Voxel-map report (M8): geometric accuracy and false change regions on real data.

    # inside the dev container:
    tools/voxel_report.py --jobs 4

Two checks, from the `voxels:` section of tools/benchmarks.yaml:

  accuracy   sequences with a surveyed point cloud (EuRoC V1/V2: a Leica laser scan of the room).
             The run's map frame is aligned to ground truth with its keyframe trajectory (SE(3)),
             then every occupied voxel is compared with the scan:
               precision    — voxels within 10 cm of a scanned point (median distance too),
               completeness — scanned points within 4 m of the trajectory that have an occupied
                              voxel within 10 cm (what the robot could see and did map).
  static     pairs of recordings of an UNCHANGED scene: a map from the first, then the second
             starts in it (--load-map, voxels included). Every confirmed change is false. Events
             are grouped into regions (connected within 1.5 voxels) and reported per 100 m² of
             mapped floor (roadmap M8 exit: ≤ 1 false change region per 100 m²), twice: all
             regions of ≥ 5 voxels (strict), and OBJECT-SIZED ones (≥ 20 voxels and ≥ 0.2 m
             across horizontally: the size of things the map is meant to track — pallets,
             carts, boxes — rather than a thin pole flickering at 3 m range).
Output: <results>/voxels/<date>_<commit>/report.md and summary.json.
"""

import argparse
import datetime
import json
import os
import pathlib
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import regression_report as rr  # noqa: E402  (also re-launches under the evo virtualenv)
from relocalization_report import gt_from_map, run  # noqa: E402
from scipy.sparse.csgraph import connected_components  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402


def read_ply_xyz(path, every=1):
    """x, y, z of an ASCII PLY (the first three vertex properties)."""
    with open(path) as f:
        n = 0
        for line in f:
            if line.startswith('element vertex'):
                n = int(line.split()[-1])
            if line.strip() == 'end_header':
                break
        data = np.loadtxt(f, usecols=(0, 1, 2), max_rows=n, dtype=np.float32)
    return data.reshape(-1, 3)[::every]


def read_tum_positions(path):
    return np.loadtxt(path, usecols=(1, 2, 3)).reshape(-1, 3)


def accuracy(run_dir, scan_path):
    voxels = read_ply_xyz(run_dir / 'voxels.ply')
    T = gt_from_map(run_dir)  # map → ground-truth frame (the scan's frame)
    v = voxels @ T[:3, :3].T + T[:3, 3]
    scan = read_ply_xyz(scan_path, every=4)  # 3.2 M points → 0.8 M is plenty at 5 cm voxels
    d_v, _ = cKDTree(scan).query(v, k=1)
    traj = read_tum_positions(run_dir / 'groundtruth.tum')[::20]
    near = cKDTree(traj).query(scan, k=1, distance_upper_bound=4.0)[0] < np.inf
    d_s, _ = cKDTree(v).query(scan[near], k=1)
    return {'voxels': int(len(v)), 'precision_10cm': float((d_v < 0.10).mean()),
            'median_distance_m': float(np.median(d_v)), 'completeness_10cm': float((d_s < 0.10).mean()),
            'scan_points_in_view': int(near.sum())}


def false_changes(run_dir, voxel):
    rows = [l.split() for l in (run_dir / 'changes.txt').read_text().splitlines()
            if l and not l.startswith('#')]
    events = np.array([[float(x) for x in r[1:4]] for r in rows]).reshape(-1, 3)
    regions = objects = 0
    if len(events):
        pairs = cKDTree(events).query_pairs(1.5 * voxel, output_type='ndarray')
        from scipy.sparse import coo_matrix
        g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])),
                       shape=(len(events), len(events))) if len(pairs) else coo_matrix((len(events),) * 2)
        _, labels = connected_components(g, directed=False)
        sizes = np.bincount(labels)
        regions = int((sizes >= 5).sum())
        for c in np.where(sizes >= 20)[0]:
            ext = np.ptp(events[labels == c], axis=0)
            objects += int(max(ext[0], ext[1]) >= 0.2)
    # Mapped floor area: known cells of the 2-D grid (map_server PGM: 205 = unknown).
    pgm = (run_dir / 'grid.pgm').read_bytes()
    header_end = 0
    for _ in range(3):  # "P5\n", "w h\n", "255\n"
        header_end = pgm.index(b'\n', header_end) + 1
    cells = np.frombuffer(pgm[header_end:], dtype=np.uint8)
    res = float(yaml.safe_load((run_dir / 'grid.yaml').read_text())['resolution'])
    area = float((cells != 205).sum()) * res * res
    return {'events': int(len(events)), 'regions': regions, 'object_regions': objects,
            'mapped_area_m2': area,
            'regions_per_100m2': regions / area * 100 if area > 0 else None,
            'object_regions_per_100m2': objects / area * 100 if area > 0 else None}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--jobs', type=int, default=1, help='runs at a time')
    parser.add_argument('--skip-run', type=pathlib.Path,
                        help='re-score an existing report folder instead of running')
    parser.add_argument('--set', action='append', default=[], metavar='SECTION.KEY=VALUE',
                        help='override a config value for every run (YAML value), e.g. '
                             '--set mapping.voxel_min_distance_m=0.25; repeatable')
    args = parser.parse_args()
    for item in args.set:
        key, _, value = item.partition('=')
        rr.OVERRIDES[key] = yaml.safe_load(value)
    registry = yaml.safe_load((rr.REPO / 'tools' / 'benchmarks.yaml').read_text())
    by_name = {s['name']: s for s in registry['sequences']}
    cfg = registry['voxels']
    commit = os.environ.get('KESTREL_COMMIT') or rr.git('rev-parse', '--short', 'HEAD')
    now = datetime.datetime.now()
    root = args.skip_run or rr.RESULTS.parent / 'voxels' / f"{now:%Y%m%d_%H%M%S}_{commit}"
    voxel = 0.05

    def available(n):
        return (rr.DATA / 'datasets' / by_name[n]['dataset'] / 'mav0').is_dir()

    acc = [a for a in cfg.get('accuracy', []) if available(a['sequence'])]
    pairs = [p for p in cfg.get('static', []) if available(p['map']) and available(p['query'])]
    with ThreadPoolExecutor(max_workers=max(1, args.jobs if not args.skip_run else 1)) as pool:
        jobs = [] if args.skip_run else [
            (by_name[a['sequence']], root / 'accuracy' / a['sequence'], []) for a in acc]
        if not args.skip_run:
            jobs += [(by_name[m], root / 'maps' / m,
                      ['--save-map', str(root / 'maps' / m / 'map.yml.gz')])
                     for m in sorted({p['map'] for p in pairs})]
        list(pool.map(lambda j: run(*j), jobs))
        if not args.skip_run:
            list(pool.map(lambda p: run(by_name[p['query']], root / f"{p['map']}__{p['query']}",
                                        ['--load-map', str(root / 'maps' / p['map'] / 'map.yml.gz')]),
                          pairs))

    rows = {'accuracy': [], 'static': []}
    for a in acc:
        r = accuracy(root / 'accuracy' / a['sequence'], rr.DATA / 'datasets' / by_name[a['sequence']]['dataset'] / a['scan'])
        stats = json.loads((root / 'accuracy' / a['sequence'] / 'run_stats.json').read_text())
        r.update(sequence=a['sequence'], integration_ms=stats['voxels']['last_integration_ms'],
                 scans=stats['voxels']['scans'], rebuilds=stats['voxels']['rebuilds'])
        rows['accuracy'].append(r)
    for p in pairs:
        r = false_changes(root / f"{p['map']}__{p['query']}", voxel)
        r.update(map=p['map'], query=p['query'])
        rows['static'].append(r)

    lines = [f'# Kestrel voxel-map report — {now:%Y-%m-%d %H:%M}', '', f'Commit `{commit}`.', '',
             '## Accuracy against a laser scan', '',
             '| Sequence | Occupied voxels | Precision (≤ 10 cm) | Median distance [m] | '
             'Completeness (≤ 10 cm) | Scans | Rebuilds | Last integration [ms] |',
             '|---|---|---|---|---|---|---|---|']
    for r in rows['accuracy']:
        lines.append(f"| {r['sequence']} | {r['voxels']} | {100 * r['precision_10cm']:.1f} % | "
                     f"{r['median_distance_m']:.3f} | {100 * r['completeness_10cm']:.1f} % | "
                     f"{r['scans']} | {r['rebuilds']} | {r['integration_ms']:.0f} |")
    lines += ['', '## False changes in unchanged scenes (second session in the first one\'s map)', '',
              '| Map | Query | Change events | Regions (≥ 5 voxels) | per 100 m² | '
              'Object-sized regions | per 100 m² | Mapped area [m²] |',
              '|---|---|---|---|---|---|---|---|']
    for r in rows['static']:
        def per(v):
            return '–' if v is None else f'{v:.2f}'
        lines.append(f"| {r['map']} | {r['query']} | {r['events']} | {r['regions']} | "
                     f"{per(r['regions_per_100m2'])} | {r['object_regions']} | "
                     f"{per(r['object_regions_per_100m2'])} | {r['mapped_area_m2']:.0f} |")
    lines += ['', 'Object-sized: ≥ 20 voxels and ≥ 0.2 m across horizontally (pallets, carts, '
              'boxes); the strict count also includes thin structures flickering at range.']
    text = '\n'.join(lines) + '\n'
    root.mkdir(parents=True, exist_ok=True)
    (root / 'report.md').write_text(text)
    (root / 'summary.json').write_text(json.dumps(rows, indent=2) + '\n')
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
