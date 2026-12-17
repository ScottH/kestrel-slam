#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# /// script
# requires-python = ">=3.10"
# dependencies = ["rosbags>=0.10", "zstandard", "numpy"]
# ///
"""Converts a Kestrel capture (ROS 2 bag, MCAP + zstd) into a ROS 1 bag that Kalibr can read.

Kalibr only runs on ROS 1 (its Docker image is Noetic) and only reads ROS 1 ``.bag`` files, while
kestrel_capture records ROS 2 MCAP. This script copies what a calibration needs, and nothing else:

    /camera/left_ir/image_raw, /camera/right_ir/image_raw   sensor_msgs/Image (mono8)
    /camera/gyro_accel/sample                               sensor_msgs/Imu   (unless --no-imu)

Topic names stay the same, so the Kalibr ``--topics`` and ``imu.yaml`` ``rostopic`` values are the
ones you know from the ROS 2 side.

It runs on the host or in any container with Python >= 3.10 and needs no ROS installation. It uses
the pure-Python ``rosbags`` library, which reads MCAP (including zstd chunks) and writes ROS 1 bags:

    uv run tools/mcap_to_ros1bag.py data/bags/calib_camera_<stamp> data/kalibr/calib_camera.bag
    # or:  python3 -m venv /tmp/rb && /tmp/rb/bin/pip install rosbags zstandard numpy
    #      /tmp/rb/bin/python tools/mcap_to_ros1bag.py <ros2 bag dir> <out.bag>

TUTORIAL NOTE — what the conversion has to get right for Kalibr:

* **Time.** Kalibr takes every measurement time from ``header.stamp``, never from the bag's
  receive time. Each message is therefore written with its bag time equal to its header stamp, so
  the ROS 1 bag is ordered by sensor time and ``--bag-from-to`` means what it says. Stamps are
  never changed: the camera-to-IMU time offset Kalibr estimates is the one Kestrel will see.
* **Stereo pairs.** ``kalibr_calibrate_cameras`` matches left and right frames by stamp. The
  Gemini syncs both IR cameras in hardware (pairs agree to ~10 µs), but the driver or USB can drop
  a frame on one side. By default the script keeps only frames whose partner is within
  ``--pair-tolerance-ms``, so a lone frame can't create a one-sided observation.
* **Laser projector.** In ``laser_mode:=interleave`` every other frame carries the projector's
  dot pattern. The dots move with the camera, so the AprilGrid detector sees false corners.
  Frames whose ``<cam>/metadata`` reports ``frame_laser_power != 0`` are dropped, the same test
  the ROS node uses (kestrel_node.cpp, onMetadata). For a calibration, recording with
  ``laser_mode:=off`` is simpler still.
* **Message format.** ROS 2 CDR bytes are converted to ROS 1 serialization by ``rosbags``. The
  only field difference for these types is ``Header.seq``, which ROS 1 has and Kalibr ignores.
"""

from __future__ import annotations

import argparse
import json
import pathlib
import struct
import sys
import time
from collections import defaultdict

import numpy as np

try:
    from rosbags.rosbag1 import Writer
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore
except ImportError:
    sys.exit('mcap_to_ros1bag: needs the rosbags library: pip install rosbags zstandard numpy '
             '(or run it with `uv run tools/mcap_to_ros1bag.py ...`)')

LASER_KEY = 'frame_laser_power'


def cdr_stamp_ns(raw: bytes | memoryview) -> int:
    """Header stamp of a CDR message whose first field is std_msgs/Header (Image, Imu, Metadata).

    CDR starts with a 4-byte encapsulation header (byte 1: 0x01 = little-endian), followed by
    Header.stamp as int32 sec + uint32 nanosec. Reading the stamp straight from the bytes avoids
    deserializing (and copying) every image in the first pass.
    """
    endian = '<' if raw[1] == 1 else '>'
    sec, nsec = struct.unpack_from(endian + 'iI', raw, 4)
    return sec * 1_000_000_000 + nsec


def laser_is_on(json_data: str) -> bool | None:
    """True / False from the driver's per-frame metadata JSON, None if it doesn't say."""
    try:
        v = json.loads(json_data).get(LASER_KEY)
    except (ValueError, AttributeError):
        return None
    if isinstance(v, bool):
        return v
    if isinstance(v, (int, float)):
        return v != 0
    return None


def paired(stamps: np.ndarray, others: np.ndarray, tol_ns: int) -> np.ndarray:
    """Mask over `stamps`: True where `others` has a stamp within tol_ns."""
    if len(others) == 0:
        return np.zeros(len(stamps), dtype=bool)
    if len(others) == 1:
        return np.abs(others[0] - stamps) <= tol_ns
    i = np.clip(np.searchsorted(others, stamps), 1, len(others) - 1)
    nearest = np.minimum(np.abs(others[i] - stamps), np.abs(others[i - 1] - stamps))
    return nearest <= tol_ns


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__.split('\n\n')[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='Example: tools/mcap_to_ros1bag.py data/bags/calib_imu_20261220_101500 '
               'data/kalibr/calib_imu.bag')
    ap.add_argument('src', type=pathlib.Path, help='ROS 2 bag directory (with metadata.yaml)')
    ap.add_argument('dst', type=pathlib.Path, help='ROS 1 bag file to write (.bag)')
    ap.add_argument('--camera', default='camera', help='driver topic prefix (default: camera)')
    ap.add_argument('--cams', default='left_ir,right_ir',
                    help='comma-separated camera streams (default: left_ir,right_ir)')
    ap.add_argument('--imu-topic', default=None,
                    help='IMU topic (default: /<camera>/gyro_accel/sample)')
    ap.add_argument('--no-imu', action='store_true',
                    help='leave the IMU out (enough for kalibr_calibrate_cameras)')
    ap.add_argument('--pair-tolerance-ms', type=float, default=1.0,
                    help='keep a stereo frame only if its partner is this close (default: 1.0)')
    ap.add_argument('--keep-unpaired', action='store_true',
                    help='keep frames without a stereo partner')
    ap.add_argument('--keep-laser-on', action='store_true',
                    help='keep frames whose metadata reports the IR projector on')
    # No lz4: rosbags writes LZ4 chunks that ROS 1's roslz4 (and so Kalibr) rejects as
    # "malformed data". bz2 reads fine in ROS 1 but is slow; images barely compress anyway.
    ap.add_argument('--compress', choices=['none', 'bz2'], default='none',
                    help='ROS 1 chunk compression (default: none; bz2 is smaller but slow)')
    ap.add_argument('--force', action='store_true', help='overwrite dst if it exists')
    args = ap.parse_args()

    if not (args.src / 'metadata.yaml').is_file():
        ap.error(f'{args.src} is not a ROS 2 bag directory (no metadata.yaml)')
    if args.dst.exists():
        if not args.force:
            ap.error(f'{args.dst} exists (use --force to overwrite)')
        args.dst.unlink()
    args.dst.parent.mkdir(parents=True, exist_ok=True)

    cam_topics = [f'/{args.camera}/{c.strip()}/image_raw' for c in args.cams.split(',') if c.strip()]
    meta_topics = {t: t.rsplit('/', 1)[0] + '/metadata' for t in cam_topics}
    imu_topic = None if args.no_imu else (args.imu_topic or f'/{args.camera}/gyro_accel/sample')
    tol_ns = int(args.pair_tolerance_ms * 1e6)

    ts2 = get_typestore(Stores.ROS2_JAZZY)   # what kestrel_capture records
    ts1 = get_typestore(Stores.ROS1_NOETIC)  # what Kalibr reads
    t0 = time.monotonic()

    with Reader(args.src) as reader:
        by_topic = defaultdict(list)
        for c in reader.connections:
            by_topic[c.topic].append(c)
        missing = [t for t in cam_topics + ([imu_topic] if imu_topic else []) if t not in by_topic]
        if missing:
            have = '\n  '.join(sorted(by_topic))
            sys.exit(f'mcap_to_ros1bag: {args.src} has no {", ".join(missing)}. Topics:\n  {have}')
        for t in cam_topics:
            types = {c.msgtype for c in by_topic[t]}
            if types != {'sensor_msgs/msg/Image'}:
                sys.exit(f'mcap_to_ros1bag: {t} is {types}, need raw sensor_msgs/msg/Image')

        # -- Pass 1: image stamps (read from the raw bytes) and laser state per frame ----------
        stamps = {t: [] for t in cam_topics}
        laser_on = {t: {} for t in cam_topics}
        meta_conns = [c for t in cam_topics for c in by_topic.get(meta_topics[t], [])]
        if not args.keep_laser_on:
            for c in meta_conns:
                if c.msgtype not in ts2.types and c.msgdef and c.msgdef.data:
                    ts2.register(get_types_from_msg(c.msgdef.data, c.msgtype))
        topic_of_meta = {meta_topics[t]: t for t in cam_topics}
        pass1 = [c for t in cam_topics for c in by_topic[t]]
        if not args.keep_laser_on:
            pass1 += [c for c in meta_conns if c.msgtype in ts2.types]
        for conn, _, raw in reader.messages(connections=pass1):
            if conn.topic in stamps:
                stamps[conn.topic].append(cdr_stamp_ns(raw))
            else:
                msg = ts2.deserialize_cdr(raw, conn.msgtype)
                on = laser_is_on(msg.json_data)
                if on is not None:
                    st = msg.header.stamp
                    laser_on[topic_of_meta[conn.topic]][st.sec * 1_000_000_000 + st.nanosec] = on

        # -- Decide which frames to keep -------------------------------------------------------
        report = {}
        keep = {}
        for t in cam_topics:
            s = np.array(sorted(set(stamps[t])), dtype=np.int64)
            ok = np.ones(len(s), dtype=bool)
            laser = np.array([laser_on[t].get(int(x), False) for x in s], dtype=bool)
            if not args.keep_laser_on:
                ok &= ~laser
            report[t] = {'frames': len(s), 'laser_on': int(laser.sum()),
                         'no_metadata': int(sum(int(x) not in laser_on[t] for x in s)),
                         'unpaired': 0}
            keep[t] = (s, ok)
        if len(cam_topics) > 1 and not args.keep_unpaired:
            # A frame survives only if every other camera has a surviving frame within tol_ns.
            # Laser-off frames of different cameras are paired with each other, which is right in
            # interleave mode: the projector state is the same on both sides of a stereo pair.
            survivors = {t: keep[t][0][keep[t][1]] for t in cam_topics}
            for t in cam_topics:
                s, ok = keep[t]
                mask = ok.copy()
                for o in cam_topics:
                    if o != t:
                        mask &= paired(s, survivors[o], tol_ns)
                report[t]['unpaired'] = int((ok & ~mask).sum())
                keep[t] = (s, mask)
        keep_set = {t: set(keep[t][0][keep[t][1]].tolist()) for t in cam_topics}

        # -- Pass 2: write the ROS 1 bag, bag time = header stamp ------------------------------
        writer = Writer(args.dst)
        if args.compress != 'none':
            writer.set_compression(getattr(Writer.CompressionFormat, args.compress.upper()))
        imu_count = 0
        written = defaultdict(int)
        first = last = None
        with writer:
            out = {}
            for t in cam_topics + ([imu_topic] if imu_topic else []):
                msgtype = by_topic[t][0].msgtype
                out[t] = writer.add_connection(t, msgtype, typestore=ts1)
            pass2 = [c for t in out for c in by_topic[t]]
            for conn, _, raw in reader.messages(connections=pass2):
                ns = cdr_stamp_ns(raw)
                if conn.topic in keep_set:
                    if ns not in keep_set[conn.topic]:
                        continue
                    keep_set[conn.topic].discard(ns)   # write a duplicated stamp only once
                else:
                    imu_count += 1
                writer.write(out[conn.topic], ns, ts2.cdr_to_ros1(raw, conn.msgtype))
                written[conn.topic] += 1
                first = ns if first is None else min(first, ns)
                last = ns if last is None else max(last, ns)

    # -- Summary -----------------------------------------------------------------------------
    size_gb = args.dst.stat().st_size / 1e9
    print(f'wrote {args.dst} ({size_gb:.2f} GB, {(last - first) / 1e9 if first else 0:.1f} s of '
          f'sensor time) in {time.monotonic() - t0:.0f} s')
    for t in cam_topics:
        r = report[t]
        laser = ('laser state not checked' if args.keep_laser_on else
                 f'{r["laser_on"]} laser-on dropped, {r["no_metadata"]} without laser metadata')
        print(f'  {t}: {written[t]} of {r["frames"]} frames ({laser}; {r["unpaired"]} unpaired '
              f'dropped)')
    if imu_topic:
        print(f'  {imu_topic}: {imu_count} samples')
    for t in cam_topics:
        # Losing half the frames to the laser is normal in interleave mode; losing many to pairing
        # means the stamps don't line up (wrong tolerance, unsynchronized cameras).
        if report[t]['unpaired'] > 0.05 * max(report[t]['frames'], 1):
            print(f'  WARNING: {report[t]["unpaired"]} frames of {t} had no stereo partner within '
                  f'{args.pair_tolerance_ms} ms; check --pair-tolerance-ms or the camera sync')

    bag = args.dst.name
    models = ' '.join(['pinhole-radtan'] * len(cam_topics))
    print('\nNext, in the Kalibr container (mount the bag\'s folder at /data):')
    print(f'  rosrun kalibr kalibr_calibrate_cameras --bag /data/{bag} --target /data/april_6x6.yaml'
          f' \\\n      --models {models} --topics {" ".join(cam_topics)}')
    if imu_topic:
        print(f'  rosrun kalibr kalibr_calibrate_imu_camera --bag /data/{bag} '
              f'--target /data/april_6x6.yaml \\\n'
              f'      --cam /data/<camchain>.yaml --imu /data/imu.yaml   '
              f'# imu.yaml: rostopic {imu_topic}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
