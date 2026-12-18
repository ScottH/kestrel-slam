#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Multi-session report (M6): build a map from one sequence, relocalize others in it.

    # inside the dev container:
    tools/relocalization_report.py                    # all pairs of tools/benchmarks.yaml
    tools/relocalization_report.py --pairs euroc_MH_01_easy:euroc_MH_02_easy

For every `relocalization:` pair of the registry:
  1. the MAP sequence runs with `run_vio --save-map` (once per map),
  2. the QUERY sequence runs with `run_vio --load-map` (map held fixed),
and the report gives, per pair:
  * relocalization time: seconds from the query's first frame until map ← odom was accepted,
  * cross-session consistency: the MAP session's keyframes are aligned to their ground truth
    once (SE(3)); the SAME transform is applied to the query's map-frame keyframes, which are
    then compared with the query's ground truth WITHOUT re-alignment. If both sessions really
    share one frame, this error is small; a wrong or imprecise relocalization shows up here,
    and only here (a per-session ATE re-aligns it away),
  * the query's own ATE (re-aligned) for reference, and loops into the map.
Datasets whose sequences share a ground-truth frame are required (EuRoC Machine Hall; TUM-VI
rooms, all in one motion-capture room).

Output: <results>/relocalization/<date>_<commit>/report.md and summary.json.
"""

import argparse
import datetime
import json
import os
import pathlib
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import regression_report as rr  # noqa: E402  (also re-launches under the evo virtualenv)
from evo.core import metrics, sync  # noqa: E402
from evo.tools import file_interface  # noqa: E402
from map_coverage import first_covered  # noqa: E402

MAX_DIFF = 0.01


def run(seq, out_dir, extra, overrides=None):
    out_dir.mkdir(parents=True, exist_ok=True)
    # rr.config_for: the sequence's config, or a copy with the --set overrides (rr.OVERRIDES);
    # `overrides` adds more for this run only (--localization-only: the query runs).
    config = rr.config_for(seq, out_dir)
    if overrides:
        cfg = yaml.safe_load(pathlib.Path(config).read_text())
        for dotted, value in overrides.items():
            node = cfg
            *parents, leaf = dotted.split('.')
            for k in parents:
                node = node.setdefault(k, {})
            node[leaf] = value
        config = out_dir.parent / f'{out_dir.name}.query.yaml'
        config.write_text(yaml.safe_dump(cfg))
    cmd = [rr.RUN_VIO, str(rr.DATA / 'datasets' / seq['dataset']),
           str(config),
           str(out_dir), *seq.get('options', []), *extra]
    with open(out_dir / 'run.log', 'w') as log:
        return subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT).returncode


def read(path):
    return file_interface.read_tum_trajectory_file(str(path))


def gt_from_map(map_dir):
    """SE(3) transform taking the map frame to the ground-truth frame (from the map session)."""
    gt, est = sync.associate_trajectories(read(map_dir / 'groundtruth.tum'),
                                          read(map_dir / 'keyframes_map.tum'), max_diff=MAX_DIFF)
    r, t, _ = est.align(gt, correct_scale=False)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = r, t
    return T


def consistency(query_dir, T_gt_map):
    """Query keyframes (map frame) vs. query ground truth, through the MAP session's alignment."""
    est_path = query_dir / 'keyframes_map.tum'
    if not est_path.exists() or est_path.stat().st_size == 0:
        return None
    gt, est = sync.associate_trajectories(read(query_dir / 'groundtruth.tum'), read(est_path),
                                          max_diff=MAX_DIFF)
    est.transform(T_gt_map)
    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((gt, est))
    rot = metrics.APE(metrics.PoseRelation.rotation_angle_deg)
    rot.process_data((gt, est))
    return {'rmse_m': ape.get_statistic(metrics.StatisticsType.rmse),
            'max_m': ape.get_statistic(metrics.StatisticsType.max),
            'rot_rmse_deg': rot.get_statistic(metrics.StatisticsType.rmse)}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--pairs', nargs='*', help='MAP:QUERY registry names (default: all)')
    parser.add_argument('--jobs', type=int, default=1, help='runs at a time')
    parser.add_argument('--set', nargs='*', default=[], metavar='KEY=VALUE',
                        help='config overrides for every run, e.g. loop_closure.min_inliers=30')
    parser.add_argument('--localization-only', action='store_true',
                        help='query runs in localization-only mode (mapping.localization_only)')
    parser.add_argument('--maps-from', type=pathlib.Path,
                        help='reuse the maps of an earlier report (its folder) instead of building')
    args = parser.parse_args()
    for kv in args.set:
        key, value = kv.split('=', 1)
        rr.OVERRIDES[key] = yaml.safe_load(value)
    query_overrides = {'mapping.localization_only': True} if args.localization_only else None

    registry = yaml.safe_load((rr.REPO / 'tools' / 'benchmarks.yaml').read_text())
    by_name = {s['name']: s for s in registry['sequences']}
    pairs = [(*p.split(':'), []) for p in args.pairs] if args.pairs else \
        [(p['map'], p['query'], p.get('query_options', [])) for p in registry['relocalization']]
    commit = os.environ.get('TURKEY_COMMIT') or rr.git('rev-parse', '--short', 'HEAD')
    now = datetime.datetime.now()
    root = rr.RESULTS.parent / 'relocalization' / f"{now:%Y%m%d_%H%M%S}_{commit}"

    def available(name):
        return (rr.DATA / 'datasets' / by_name[name]['dataset'] / 'mav0').is_dir()

    # Runs in two parallel waves: every map first, then every query (each needs its map).
    pairs = [p for p in pairs if available(p[0]) and available(p[1])]
    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        if args.maps_from:
            for m in sorted({p[0] for p in pairs}):
                (root / 'maps').mkdir(parents=True, exist_ok=True)
                (root / 'maps' / m).symlink_to((args.maps_from / 'maps' / m).resolve())
        else:
            list(pool.map(lambda m: run(by_name[m], root / 'maps' / m,
                                        ['--save-map', str(root / 'maps' / m / 'map.yml.gz')]),
                          sorted({p[0] for p in pairs})))

        def query(p):
            m, q, opts = p
            tag = ('_from' + opts[1]) if opts[:1] == ['--start-frame'] else ''
            run(by_name[q], root / f'{m}__{q}{tag}',
                ['--load-map', str(root / 'maps' / m / 'map.yml.gz'), *opts], query_overrides)
        list(pool.map(query, pairs))

    rows, maps = [], {}
    for map_name, query_name, query_options in pairs:
        if not available(map_name) or not available(query_name):
            print(f'{map_name} → {query_name}: data not found, skipped', file=sys.stderr)
            continue
        map_dir = root / 'maps' / map_name
        map_file = map_dir / 'map.yml.gz'
        if map_name not in maps:
            maps[map_name] = gt_from_map(map_dir) if map_file.exists() else None
        tag = ('_from' + query_options[1]) if query_options[:1] == ['--start-frame'] else ''
        query_dir = root / f'{map_name}__{query_name}{tag}'
        stats_file = query_dir / 'run_stats.json'
        stats = json.loads(stats_file.read_text()) if stats_file.exists() else {}
        reloc = stats.get('relocalized_after_s', -1)
        row = {'map': map_name, 'query': query_name + (f' (from frame {query_options[1]})' if tag else ''),
               'relocalized_after_s': reloc,
               'map_file_mb': map_file.stat().st_size / 1e6 if map_file.exists() else None}
        if map_file.exists():
            row['first_covered_s'] = first_covered(map_dir, query_dir)
        if reloc is not None and reloc >= 0 and maps[map_name] is not None:
            row['consistency'] = consistency(query_dir, maps[map_name])
            own = rr.evaluate(query_dir, 'keyframes_map.tum')
            row['ate_own_m'] = own['ate_rmse_m'] if own else None
        row['loops'] = stats.get('loops')
        row['wall_s'] = stats.get('wall_s')
        row['loop_closer_s'] = stats.get('loop_closer_s')
        rows.append(row)
        c = row.get('consistency') or {}
        print(f"  relocalized after {reloc:.1f} s, consistency {c.get('rmse_m')}", file=sys.stderr,
              flush=True)

    def f(v, p='{:.3f}'):
        return '–' if v is None else p.format(v)

    lines = [f'# Turkey relocalization report — {now:%Y-%m-%d %H:%M}', '',
             f'Commit `{commit}`. Map built from the first sequence (`run_vio --save-map`), '
             'held fixed; the second relocalizes in it (`--load-map`)'
             + (', **localization only** (frozen map).' if args.localization_only else '.'), '',
             '| Map | Query | First mapped view [s] | Relocalized after [s] | after first view [s] | '
             'Cross-session RMSE [m] | max [m] | rot RMSE [°] | Query ATE own [m] | Loops | '
             'Map file [MB] | Wall [s] | Loop closer [s] |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        c = r.get('consistency') or {}
        reloc = r['relocalized_after_s']
        first = r.get('first_covered_s')
        delay = reloc - first if first is not None and reloc is not None and reloc >= 0 else None
        lines.append(f"| {r['map']} | {r['query']} | {f(first, '{:.1f}')} | "
                     f"{f(reloc, '{:.1f}') if reloc is not None and reloc >= 0 else '**never**'} | "
                     f"{f(delay, '{:.1f}')} | "
                     f"{f(c.get('rmse_m'))} | {f(c.get('max_m'))} | {f(c.get('rot_rmse_deg'), '{:.2f}')} | "
                     f"{f(r.get('ate_own_m'))} | {r.get('loops')} | {f(r.get('map_file_mb'), '{:.0f}')} | "
                     f"{f(r.get('wall_s'), '{:.0f}')} | {f(r.get('loop_closer_s'), '{:.0f}')} |")
    lines += ['', '*First mapped view*: from ground truth, when the query first comes within 1.5 m '
              'and 30° of a map keyframe (tools/map_coverage.py); relocalization cannot happen '
              'earlier. *after first view*: the relocalizer delay itself.',
              '', '*Cross-session RMSE*: the query\'s keyframes in the map frame vs. its ground truth '
              'through the MAP session\'s ground-truth alignment (no re-alignment): the error of '
              'putting both sessions in one frame. *Query ATE own*: the usual re-aligned ATE.']
    text = '\n'.join(lines) + '\n'
    root.mkdir(parents=True, exist_ok=True)
    (root / 'report.md').write_text(text)
    (root / 'summary.json').write_text(json.dumps(rows, indent=2, default=float) + '\n')
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
