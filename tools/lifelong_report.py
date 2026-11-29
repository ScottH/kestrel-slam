#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Lifelong-mapping report (M7): a chain of sessions, each starting in the previous one's map.

    # inside the dev container:
    tools/lifelong_report.py                      # all chains of tools/benchmarks.yaml
    tools/lifelong_report.py --chains tumvi_rooms

Each chain is a list of sequences. Session 1 builds a map (`run_vio --save-map`); session k loads
the map saved by session k−1 and saves the updated one (`--load-map ... --save-map ...`), so
persistence evidence, pruning and culling accumulate over the chain as on a robot running for
days. Per session the report gives:
  * relocalization time and cross-session consistency (through session 1's ground-truth
    alignment, as in relocalization_report.py),
  * the map after the session: file size, keyframes with features, 3D points,
  * persistence: observations, points pruned, and the PRUNED FRACTION of observed points. The
    benchmark scenes are static, so every pruned point is a false prune (roadmap M7 exit: < 2 %).
Output: <results>/lifelong/<date>_<commit>/report.md and summary.json.
"""

import argparse
import datetime
import json
import os
import pathlib
import sys
from concurrent.futures import ThreadPoolExecutor

import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import regression_report as rr  # noqa: E402  (also re-launches under the evo virtualenv)
from relocalization_report import consistency, gt_from_map, run  # noqa: E402


def map_summary(path):
    """Keyframes with features and 3D points of a saved map (reads the gzip YAML with OpenCV)."""
    import cv2
    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    kfs = fs.getNode('keyframes')
    with_features = points = 0
    for i in range(kfs.size()):
        pts = kfs.at(i).getNode('points').mat()
        if pts is not None and pts.size:
            with_features += 1
            points += int((pts[:, 2] > 0).sum())
    n = kfs.size()
    fs.release()
    return {'keyframes': n, 'with_features': with_features, 'points': points,
            'file_mb': path.stat().st_size / 1e6}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--chains', nargs='*', help='chain names (default: all)')
    parser.add_argument('--jobs', type=int, default=1,
                        help='chains at a time (sessions within a chain are sequential)')
    args = parser.parse_args()

    registry = yaml.safe_load((rr.REPO / 'tools' / 'benchmarks.yaml').read_text())
    by_name = {s['name']: s for s in registry['sequences']}
    chains = {c['name']: c['sessions'] for c in registry['lifelong']}
    if args.chains:
        chains = {k: v for k, v in chains.items() if k in args.chains}
    commit = os.environ.get('KESTREL_COMMIT') or rr.git('rev-parse', '--short', 'HEAD')
    now = datetime.datetime.now()
    root = rr.RESULTS.parent / 'lifelong' / f"{now:%Y%m%d_%H%M%S}_{commit}"

    def run_chain(item):
        chain, sessions = item
        return chain_rows(chain, sessions)

    def chain_rows(chain, sessions):
        rows = []
        sessions = [s for s in sessions
                    if (rr.DATA / 'datasets' / by_name[s]['dataset'] / 'mav0').is_dir()]
        prev_map, T_gt_map = None, None
        for k, name in enumerate(sessions):
            out = root / chain / f'{k + 1:02d}_{name}'
            map_file = out / 'map.yml.gz'
            extra = ['--save-map', str(map_file)] + (['--load-map', str(prev_map)] if prev_map else [])
            print(f'{chain} session {k + 1}: {name} ...', file=sys.stderr, flush=True)
            run(by_name[name], out, extra)
            stats_file = out / 'run_stats.json'
            stats = json.loads(stats_file.read_text()) if stats_file.exists() else {}
            p = stats.get('persistence', {})
            observed = p.get('detected', 0) + p.get('missed', 0) + p.get('seen_through', 0)
            row = {'chain': chain, 'session': k + 1, 'sequence': name,
                   'relocalized_after_s': stats.get('relocalized_after_s') if prev_map else 0.0,
                   'observations': observed, 'pruned': p.get('pruned', 0),
                   'pruned_fraction': p.get('pruned', 0) / observed if observed else None,
                   'occluded': p.get('occluded', 0),
                   'frame_ms_median': stats.get('frame_ms_median'),
                   'frame_ms_p95': stats.get('frame_ms_p95')}
            if map_file.exists():
                row['map'] = map_summary(map_file)
            if k == 0 and map_file.exists():
                T_gt_map = gt_from_map(out)
            elif T_gt_map is not None and (row['relocalized_after_s'] or -1) >= 0:
                row['consistency'] = consistency(out, T_gt_map)
            rows.append(row)
            print(f"  map {row.get('map')}, pruned {row['pruned']} of {observed} observed",
                  file=sys.stderr, flush=True)
            prev_map = map_file if map_file.exists() else prev_map
        return rows

    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        rows = [r for chain_result in pool.map(run_chain, chains.items()) for r in chain_result]

    def f(v, p='{:.3f}'):
        return '–' if v is None else p.format(v)

    lines = [f'# Kestrel lifelong-mapping report — {now:%Y-%m-%d %H:%M}', '',
             f'Commit `{commit}`. Each session starts in the map saved by the previous one.', '',
             '| Chain | # | Sequence | Relocalized after [s] | Cross-session RMSE [m] | '
             'Map: keyframes (with features) | Map: 3D points | Map file [MB] | '
             'Persistence observations | Pruned | Pruned fraction | ms/frame med / p95 |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        m, c = r.get('map') or {}, r.get('consistency') or {}
        reloc = r['relocalized_after_s']
        reloc_s = '(map)' if r['session'] == 1 else (f(reloc, '{:.1f}') if reloc is not None and reloc >= 0 else '**never**')
        lines.append(
            f"| {r['chain']} | {r['session']} | {r['sequence']} | {reloc_s} | {f(c.get('rmse_m'))} | "
            f"{m.get('keyframes', '–')} ({m.get('with_features', '–')}) | {m.get('points', '–')} | "
            f"{f(m.get('file_mb'), '{:.1f}')} | {r['observations']} | {r['pruned']} | "
            f"{f(r['pruned_fraction'] and 100 * r['pruned_fraction'], '{:.2f} %')} | "
            f"{f(r['frame_ms_median'], '{:.0f}')} / {f(r['frame_ms_p95'], '{:.0f}')} |")
    lines += ['', 'The benchmark scenes are static: every pruned point is a false prune.']
    text = '\n'.join(lines) + '\n'
    root.mkdir(parents=True, exist_ok=True)
    (root / 'report.md').write_text(text)
    (root / 'summary.json').write_text(json.dumps(rows, indent=2, default=float) + '\n')
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
