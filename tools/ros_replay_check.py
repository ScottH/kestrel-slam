#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Bag replay through the ROS node must give exactly the offline runner's results (M9).

    # inside the dev container, after `colcon build` (ROS and /ws/install sourced):
    tools/ros_replay_check.py                         # the CI clip (TUM-VI room1, 40 s)
    tools/ros_replay_check.py --dataset tumvi/room2_512_16 --config kestrel_core/config/tumvi_512.yaml
    tools/ros_replay_check.py --set estimator.pipelined=true --out /data/results/ros_replay_pipelined

Steps:
  1. Converts the dataset to a Gemini-layout bag (tools/asl_to_bag.py) unless it exists.
  2. Runs `run_vio` on the dataset (the offline reference).
  3. Launches `bag.launch.py` (deterministic replay, simulated time) and, alongside it, a monitor
     that subscribes to every output topic and to TF.
  4. Compares the result files byte for byte, and checks the ROS side:
       * every output topic published (rates and counts in the report),
       * TF: map → odom → base_link present; every frame has exactly ONE parent (no conflicts
         with the driver's / the bag's static transforms),
       * /kestrel/status: per-frame processing time and node latency (p50 / p95 / max).
Writes report.md and report.json; exits 1 if anything fails.
"""

import argparse
import filecmp
import json
import math
import os
import pathlib
import subprocess
import sys
import threading
import time

REPO = pathlib.Path(__file__).resolve().parent.parent
DATA = pathlib.Path(os.environ.get('KESTREL_DATA', '/data'))
RUN_VIO = os.environ.get('RUN_VIO', '/ws/install/kestrel_core/lib/kestrel_core/run_vio')
EVO_PYTHON = os.environ.get('EVO_PYTHON', '/opt/evo/bin/python')
# Same tolerance as the CI regression test (tools/benchmarks.yaml ci_tolerances): runs that are
# not bit-identical (calibration through TF, live threads) must be equally accurate.
ATE_RELATIVE, ATE_ABSOLUTE_M = 0.25, 0.01
COMPARED = ('estimate.tum', 'estimate_map.tum', 'keyframes_map.tum', 'loops.txt', 'grid.pgm',
            'grid.yaml')

# topic → (message type, required). Not required: only published when there is something to
# show (changes appear only when the scene changes).
TOPICS = {
    '/odom': ('nav_msgs.msg.Odometry', True),
    '/map': ('nav_msgs.msg.OccupancyGrid', True),
    '/kestrel/status': ('kestrel_interfaces.msg.Status', True),
    '/kestrel/pose': ('geometry_msgs.msg.PoseStamped', True),
    '/kestrel/path': ('nav_msgs.msg.Path', True),
    '/kestrel/pose_graph': ('visualization_msgs.msg.MarkerArray', True),
    '/kestrel/landmarks': ('sensor_msgs.msg.PointCloud2', True),
    '/kestrel/voxels': ('sensor_msgs.msg.PointCloud2', True),
    '/kestrel/map_points': ('sensor_msgs.msg.PointCloud2', True),
    '/kestrel/changes': ('visualization_msgs.msg.MarkerArray', False),
}


def percentile(values, p):
    if not values:
        return 0.0
    v = sorted(values)
    return v[int(p * (len(v) - 1))]


class Monitor:
    """Subscribes to every output and to TF while the launch runs (its own rclpy context)."""

    def __init__(self):
        import importlib

        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from tf2_msgs.msg import TFMessage

        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('kestrel_replay_monitor')
        self.counts, self.first, self.last = {}, {}, {}
        self.status = []
        self.odom_cov, self.odom_cov_unknown = [], 0
        self.parents = {}  # child → set of parents (from /tf and /tf_static)
        self.lock = threading.Lock()
        reliable = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, (kind, _) in TOPICS.items():
            module, name = kind.rsplit('.', 1)
            msg_type = getattr(importlib.import_module(module), name)
            qos = latched if topic == '/map' else reliable
            self.node.create_subscription(msg_type, topic, self._make_callback(topic), qos)
        self.node.create_subscription(TFMessage, '/tf', self._tf, reliable)
        self.node.create_subscription(TFMessage, '/tf_static', self._tf, latched)
        self.stop = False
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _make_callback(self, topic):
        def callback(msg):
            now = time.monotonic()
            with self.lock:
                self.counts[topic] = self.counts.get(topic, 0) + 1
                self.first.setdefault(topic, now)
                self.last[topic] = now
                if topic == '/odom':
                    c = msg.pose.covariance
                    if c[0] >= 0:  # -1: unknown (before the first covariance)
                        diag = [c[7 * i] for i in range(6)]
                        self.odom_cov.append((min(diag) > 0, (c[0] + c[7] + c[14]) ** 0.5,
                                              c[35] ** 0.5))
                    else:
                        self.odom_cov_unknown += 1
                if topic == '/kestrel/status':
                    self.status.append((msg.frame_ms, msg.latency_ms, msg.queue_frames,
                                        msg.keyframe, msg.solve_ms, msg.localized))
        return callback

    def exercise_services(self, map_path, after_frames=300):
        """Live mode: save the map after `after_frames` frames, load it again (a new session in
        the saved map), and record whether and when the node relocalizes."""
        from kestrel_interfaces.srv import LoadMap, SaveMap
        self.services = {'save': None, 'load': None, 'relocalized_after_frames': None}

        def call(client, request):
            if not client.wait_for_service(timeout_sec=10.0):
                return None
            future = client.call_async(request)
            deadline = time.monotonic() + 60
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            return future.result() if future.done() else None

        def run():
            while not self.stop:
                with self.lock:
                    n = len(self.status)
                if n >= after_frames:
                    break
                time.sleep(0.1)
            if self.stop:
                return
            save = self.node.create_client(SaveMap, '/kestrel/save_map')
            load = self.node.create_client(LoadMap, '/kestrel/load_map')
            r = call(save, SaveMap.Request(path=str(map_path)))
            self.services['save'] = bool(r and r.success and pathlib.Path(map_path).exists())
            r = call(load, LoadMap.Request(path=str(map_path)))
            self.services['load'] = bool(r and r.success)
            with self.lock:
                self.load_index = len(self.status)

        self.load_index = None
        threading.Thread(target=run, daemon=True).start()

    def relocalized_after_load(self):
        """Frames from the load until /kestrel/status reported localized again (None: never)."""
        with self.lock:
            if self.load_index is None:
                return None
            after = self.status[self.load_index:]
        # The new session starts unlocalized; wait for the first unlocalized frame, then the
        # first localized one.
        seen_lost = False
        for k, s in enumerate(after):
            if not s[5]:
                seen_lost = True
            elif seen_lost:
                return k
        return None

    def _tf(self, msg):
        with self.lock:
            for t in msg.transforms:
                self.parents.setdefault(t.child_frame_id, set()).add(t.header.frame_id)

    def _spin(self):
        while not self.stop and self.rclpy.ok():
            self.rclpy.spin_once(self.node, timeout_sec=0.1)

    def close(self):
        self.stop = True
        self.thread.join(timeout=5)
        self.node.destroy_node()
        self.rclpy.shutdown()

    def summary(self):
        with self.lock:
            topics = {}
            for topic, (_, required) in TOPICS.items():
                n = self.counts.get(topic, 0)
                span = self.last.get(topic, 0) - self.first.get(topic, 0)
                topics[topic] = {'count': n, 'rate_hz': (n - 1) / span if n > 1 and span > 0 else 0,
                                 'required': required}
            frame_ms = [s[0] for s in self.status]
            latency = [s[1] for s in self.status]
            solve = [s[4] for s in self.status if s[3]]
            parents = {c: sorted(p) for c, p in self.parents.items()}
        return {
            'topics': topics,
            'tf_parents': parents,
            'status_messages': len(self.status),
            'frame_ms': {'p50': percentile(frame_ms, 0.5), 'p95': percentile(frame_ms, 0.95),
                         'max': max(frame_ms, default=0)},
            'latency_ms': {'p50': percentile(latency, 0.5), 'p95': percentile(latency, 0.95),
                           'max': max(latency, default=0)},
            'solve_ms': {'p50': percentile(solve, 0.5), 'p95': percentile(solve, 0.95)},
            'max_queue': max((s[2] for s in self.status), default=0),
            'odom_covariance': self._odom_cov_summary(),
        }

    def _odom_cov_summary(self):
        known = self.odom_cov
        n = len(known) + self.odom_cov_unknown
        if not n:
            return None
        first = known[len(known) // 10] if known else None
        last = known[-1] if known else None
        return {
            'known_fraction': len(known) / n,
            'positive_definite_diagonal': all(k[0] for k in known),
            'position_sigma_m': [first[1], last[1]] if known else None,
            'yaw_sigma_deg': [math.degrees(first[2]), math.degrees(last[2])] if known else None,
        }


def ate(run_dir, estimate):
    """ATE RMSE [m] via tools/evaluate.py (evo lives in its own venv, /opt/evo)."""
    code = ('import json, sys; sys.path.insert(0, sys.argv[1]); from evaluate import evaluate; '
            'r = evaluate(sys.argv[2], sys.argv[3]); print(json.dumps(r))')
    out = subprocess.run([EVO_PYTHON, '-c', code, str(REPO / 'tools'), str(run_dir), estimate],
                         capture_output=True, text=True)
    try:
        result = json.loads(out.stdout.strip().splitlines()[-1])
        return result['ate_rmse_m'] if result else None
    except (IndexError, ValueError, KeyError):
        return None


def check_calibration(config, stats_file, failures):
    """The calibration the node built from camera_info + TF equals the YAML's (to 1e-9)."""
    import numpy as np
    import yaml
    cam = yaml.safe_load(config.read_text())['camera']
    used = json.loads(stats_file.read_text())['camera']
    worst = 0.0
    for side in ('left', 'right'):
        c = cam[side]
        want = [c['fx'], c['fy'], c['cx'], c['cy']]
        worst = max(worst, float(np.max(np.abs(np.subtract(want, used[side]['fx_fy_cx_cy'])))))
        d_want = list(c.get('distortion', [0, 0, 0, 0]))
        d_used = used[side]['distortion'][:len(d_want)]
        worst = max(worst, float(np.max(np.abs(np.subtract(d_want, d_used)))))
        T_want = np.array(cam[f'T_imu_{side}'], dtype=float).reshape(-1)
        worst = max(worst, float(np.max(np.abs(T_want - np.array(used[f'T_imu_{side}'])))))
    if worst > 1e-9:
        failures.append(f'calibration from camera_info + TF differs from the YAML by {worst:.2e}')
    return worst


def nav2_load(grid_yaml, failures):
    """Nav2's map_server loads the node's grid (M8 exit: "2D grid accepted by Nav2")."""
    import re
    server = subprocess.Popen(['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args',
                               '-p', f'yaml_filename:={grid_yaml}', '-r', '__node:=kestrel_check_map_server',
                               '-r', 'map:=kestrel_check_map'],
                              stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    result = 'FAILED'
    try:
        ok = True
        for transition in ('configure', 'activate'):
            out = subprocess.run(['ros2', 'lifecycle', 'set', '/kestrel_check_map_server',
                                  transition], capture_output=True, text=True, timeout=30)
            ok = ok and 'successful' in out.stdout.lower()
        echo = subprocess.run(['ros2', 'topic', 'echo', '--once', '--qos-durability',
                               'transient_local', '--qos-reliability', 'reliable',
                               '/kestrel_check_map', '--field', 'info'],
                              capture_output=True, text=True, timeout=30)
        width = re.search(r'width: (\d+)', echo.stdout)
        height = re.search(r'height: (\d+)', echo.stdout)
        if ok and width and height:
            result = f"loaded {width.group(1)} x {height.group(1)} cells"
    except subprocess.TimeoutExpired:
        pass
    finally:
        server.terminate()
        server.wait(timeout=10)
    if result == 'FAILED':
        failures.append('Nav2 map_server could not load grid.yaml')
    return result


def bag_counts(bag):
    """Message count per topic, from `ros2 bag info`."""
    import re
    out = subprocess.run(['ros2', 'bag', 'info', str(bag)], capture_output=True, text=True).stdout
    return {m.group(1): int(m.group(2))
            for m in re.finditer(r'Topic: (\S+) \| Type: \S+ \| Count: (\d+)', out)}


def check_tf(parents, failures):
    for child, ps in parents.items():
        if len(ps) > 1:
            failures.append(f'TF conflict: {child} has parents {ps}')
    for child, parent in (('odom', 'map'), ('base_link', 'odom')):
        if parent not in parents.get(child, []):
            failures.append(f'TF {parent} → {child} never published')


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--dataset', default='ci/tumvi_room1_40s', help='under $KESTREL_DATA/datasets')
    ap.add_argument('--config', default='kestrel_core/config/tumvi_512.yaml')
    ap.add_argument('--set', action='append', default=[], metavar='SECTION.KEY=VALUE',
                    help='override a config value for both runs (YAML value), e.g. '
                    'estimator.pipelined=true')
    ap.add_argument('--bag', type=pathlib.Path, help='default: $KESTREL_DATA/bags/<dataset name>')
    ap.add_argument('--out', type=pathlib.Path, default=DATA / 'results' / 'ros_replay_check')
    ap.add_argument('--rate', default='1.0', help='bag playback rate (results do not depend on it)')
    ap.add_argument('--calibration', default='yaml', choices=('yaml', 'camera_info'))
    ap.add_argument('--launch-arg', action='append', default=[], metavar='NAME:=VALUE',
                    help='extra argument for bag.launch.py (repeatable)')
    ap.add_argument('--mode', default='deterministic', choices=('deterministic', 'live'),
                    help='live: loop closure in its own thread and IMU-rate odometry, as on the '
                    'robot. Results are then not compared (thread timing varies); topics, TF '
                    'and latency are checked and reported')
    a = ap.parse_args()
    # Own ROS graph (as `slam --bag`): another replay or a live driver on the same domain would mix
    # its messages into this one. Set before the monitor's rclpy.init() and the launch start.
    if os.environ.get('KESTREL_REPLAY_DOMAIN', 'private') != 'shared':
        os.environ['ROS_DOMAIN_ID'] = str(50 + os.getpid() % 50)
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

    dataset = DATA / 'datasets' / a.dataset
    config = REPO / a.config
    bag = a.bag or DATA / 'bags' / pathlib.Path(a.dataset).name
    a.out.mkdir(parents=True, exist_ok=True)
    if a.set:  # run_vio and the node get the same modified copy
        import yaml
        cfg = yaml.safe_load(config.read_text())
        for item in a.set:
            dotted, _, value = item.partition('=')
            node = cfg
            *parents, leaf = dotted.split('.')
            for k in parents:
                node = node.setdefault(k, {})
            node[leaf] = yaml.safe_load(value)
        config = a.out / 'config.yaml'
        config.write_text(yaml.safe_dump(cfg))
    offline, ros = a.out / 'offline', a.out / 'ros'
    failures = []

    if not bag.exists():
        print(f'converting {dataset} → {bag}', flush=True)
        subprocess.run([sys.executable, str(REPO / 'tools' / 'asl_to_bag.py'), str(dataset),
                        str(config), str(bag)], check=True)

    print('offline: run_vio', flush=True)
    offline.mkdir(exist_ok=True)
    with open(a.out / 'offline.log', 'w') as log:
        rc = subprocess.run([RUN_VIO, str(dataset), str(config), str(offline)], stdout=log,
                            stderr=subprocess.STDOUT).returncode
    if rc != 0:
        failures.append(f'run_vio failed ({rc}), see offline.log')

    print('ROS: bag replay through kestrel_node', flush=True)
    for f in COMPARED:
        (ros / f).unlink(missing_ok=True)
    monitor = Monitor()
    if a.mode == 'live':
        monitor.exercise_services(ros / 'service_test_map.yml.gz')
    t0 = time.monotonic()
    with open(a.out / 'ros.log', 'w') as log:
        launch = subprocess.run(
            ['ros2', 'launch', 'kestrel_ros', 'bag.launch.py', f'bag:={bag}',
             f'config_file:={config}', f'output_dir:={ros}', f'rate:={a.rate}',
             f'calibration:={a.calibration}',
             *([] if a.mode == 'deterministic' else
               ['deterministic:=false', 'odom_source:=imu', 'max_queue_frames:=0']),
             *a.launch_arg],
            stdout=log, stderr=subprocess.STDOUT, timeout=3600)
    wall = time.monotonic() - t0
    time.sleep(0.5)
    summary = monitor.summary()
    services = None
    if a.mode == 'live':
        services = dict(monitor.services)
        services['relocalized_after_frames'] = monitor.relocalized_after_load()
        if not services['save']:
            failures.append('~/save_map failed')
        if not services['load']:
            failures.append('~/load_map failed')
        elif services['relocalized_after_frames'] is None:
            failures.append('no relocalization after ~/load_map')
    monitor.close()
    if launch.returncode != 0:
        failures.append(f'launch exited with {launch.returncode}, see ros.log')

    identical = {}
    for f in COMPARED:
        a_file, b_file = offline / f, ros / f
        if not a_file.exists():
            identical[f] = 'missing offline'
        elif not b_file.exists():
            identical[f] = 'missing from the node'
        else:
            identical[f] = 'identical' if filecmp.cmp(a_file, b_file, shallow=False) else 'DIFFERENT'
    # Bit-identical results are expected only for a deterministic replay with the YAML's own
    # calibration: through camera_info + TF the extrinsics pass a quaternion (last-bit changes),
    # and the VIO amplifies any difference (single runs vary ±50 %, theory ch. 07). Those modes
    # must be equally ACCURATE instead.
    exact = a.mode == 'deterministic' and a.calibration == 'yaml'
    for f, verdict in identical.items():
        if verdict != 'identical' and exact:
            failures.append(f'{f}: {verdict}')
    if (offline / 'groundtruth.tum').exists() and ros.exists():
        (ros / 'groundtruth.tum').write_bytes((offline / 'groundtruth.tum').read_bytes())
    accuracy = {}
    for name, est in (('VIO', 'estimate.tum'), ('SLAM final', 'keyframes_map.tum')):
        off, node = ate(offline, est), ate(ros, est)
        accuracy[name] = (off, node)
        if (off is None or node is None) and a.mode == 'deterministic':
            failures.append(f'ATE {name}: not computable (offline {off}, node {node})')
        elif (not exact and a.mode == 'deterministic'  # live: ~/load_map restarts the session
              and node > max(off * (1 + ATE_RELATIVE), off + ATE_ABSOLUTE_M)):
            failures.append(f'ATE {name}: node {node:.3f} m vs. run_vio {off:.3f} m')
    received = None
    if (ros / 'node_stats.json').exists():
        stats = json.loads((ros / 'node_stats.json').read_text())
        counts = bag_counts(bag)
        received = {'imu': (stats.get('imu_received'), counts.get('/camera/gyro_accel/sample')),
                    'frames': (stats.get('frames_received'),
                               counts.get('/camera/left_ir/image_raw'))}
        # Lost input would make a replay differ from run_vio for reasons that are not the
        # algorithm's (e.g. a starved node on a loaded machine).
        for what, (got, sent) in received.items():
            if a.mode == 'deterministic' and got is not None and sent and got < sent:
                failures.append(f'the node received {got} of {sent} {what} messages')
        # Mixed input (a second publisher): the node drops repeated / older stamps and says so.
        if stats.get('stale_frames', 0) or stats.get('max_input_publishers', 1) > 1:
            failures.append(f"mixed input: {stats.get('stale_frames')} stale frames, up to "
                            f"{stats.get('max_input_publishers')} publishers on an input topic")
    nav2 = nav2_load(ros / 'grid.yaml', failures) if (ros / 'grid.yaml').exists() else 'no grid'
    calibration_error = None
    if a.calibration == 'camera_info' and (ros / 'node_stats.json').exists():
        calibration_error = check_calibration(config, ros / 'node_stats.json', failures)
    for topic, s in summary['topics'].items():
        if s['required'] and s['count'] == 0:
            failures.append(f'{topic} never published')
    check_tf(summary['tf_parents'], failures)
    oc = summary['odom_covariance']
    if not oc or oc['known_fraction'] < 0.5:
        failures.append(f"/odom covariance missing on most messages: {oc}")
    elif not oc['positive_definite_diagonal']:
        failures.append('/odom covariance has non-positive variances')

    report = {'dataset': a.dataset, 'bag': str(bag), 'rate': a.rate, 'wall_s': wall,
              'mode': a.mode, 'accuracy_ate_m': accuracy, 'services': services,
              'nav2_map_server': nav2, 'received': received,
              'calibration_max_error': calibration_error,
              'calibration': a.calibration, 'files': identical, **summary,
              'failures': failures, 'passed': not failures}
    (a.out / 'report.json').write_text(json.dumps(report, indent=2, default=list))
    lines = [f'# ROS replay check: {a.dataset}', '',
             f"**{'PASSED' if not failures else 'FAILED'}**, {a.mode} bag replay at rate {a.rate}, "
             f'{wall:.0f} s wall time, calibration from {a.calibration}.', '',
             '| Result file | node vs. run_vio |', '|---|---|']
    if not exact:
        lines += ['| (not expected to be bit-identical in this mode: accuracy compared) | |']
    lines += ['', '| ATE RMSE [m] | run_vio | node |', '|---|---:|---:|']
    lines += [f"| {n} | {o if o is None else f'{o:.4f}'} | {r if r is None else f'{r:.4f}'} |"
              for n, (o, r) in accuracy.items()]
    lines += ['', f'Nav2 map_server with the node\'s `grid.yaml`: {nav2}.']
    if oc and oc['position_sigma_m']:
        lines += ['', f"/odom covariance: known on {100 * oc['known_fraction']:.0f} % of the "
                      f"messages; position σ {oc['position_sigma_m'][0]:.3f} → "
                      f"{oc['position_sigma_m'][1]:.3f} m, yaw σ {oc['yaw_sigma_deg'][0]:.2f} → "
                      f"{oc['yaw_sigma_deg'][1]:.2f}° over the run."]
    if received:
        lines += ['', 'Received by the node: ' + ', '.join(
            f'{w} {got}/{sent}' for w, (got, sent) in received.items()) + '.']
    if services is not None:
        reloc = services['relocalized_after_frames']
        lines += ['', f"Services (live): save_map {'ok' if services['save'] else 'FAILED'}, "
                      f"load_map {'ok' if services['load'] else 'FAILED'}, relocalized in the "
                      f"loaded map after "
                      f"{'never' if reloc is None else f'{reloc} frames'}."]
    if calibration_error is not None:
        lines += ['', f'Calibration from camera_info + TF vs. YAML: max difference '
                      f'{calibration_error:.1e}.']
    lines += [f'| `{f}` | {v} |' for f, v in identical.items()]
    lines += ['', '| Topic | Messages | Rate [Hz] |', '|---|---:|---:|']
    lines += [f"| `{t}` | {s['count']} | {s['rate_hz']:.1f} |" for t, s in summary['topics'].items()]
    fm, lat, sv = summary['frame_ms'], summary['latency_ms'], summary['solve_ms']
    lines += ['', '| Timing [ms] | p50 | p95 | max |', '|---|---:|---:|---:|',
              f"| processing per frame | {fm['p50']:.1f} | {fm['p95']:.1f} | {fm['max']:.1f} |",
              f"| latency (arrival → result) | {lat['p50']:.1f} | {lat['p95']:.1f} | "
              f"{lat['max']:.1f} |",
              f"| keyframe solve | {sv['p50']:.1f} | {sv['p95']:.1f} | |", '',
              f"Largest frame backlog: {summary['max_queue']}.", '',
              'TF parents: ' + ', '.join(f'{c} ← {"/".join(p)}'
                                          for c, p in sorted(summary['tf_parents'].items()))]
    if failures:
        lines += ['', '## Failures', ''] + [f'- {f}' for f in failures]
    (a.out / 'report.md').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
