#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Converts an ASL-format dataset (EuRoC / TUM-VI) into a ROS 2 bag that looks like the Orbbec
Gemini 335L driver's output, so the ROS node can be tested before any camera recording exists.

    # inside the dev container (ROS sourced):
    tools/asl_to_bag.py /data/datasets/ci/tumvi_room1_40s kestrel_core/config/tumvi_512.yaml \\
        /data/bags/ci_tumvi_room1_40s

Topics (camera name "camera", as recorded by tools' capture app):
    /camera/left_ir/image_raw,  /camera/right_ir/image_raw     sensor_msgs/Image (mono8)
    /camera/left_ir/camera_info, /camera/right_ir/camera_info  sensor_msgs/CameraInfo
    /camera/gyro_accel/sample                                  sensor_msgs/Imu
    /tf_static        base_link → camera_imu_frame (identity), camera_imu_frame →
                      camera_{left,right}_ir_optical_frame (the config's T_imu_left / T_imu_right)
    /groundtruth/pose geometry_msgs/PoseStamped (if the dataset has ground truth)
camera_info carries the config's raw intrinsics and distortion, so a node calibrating from
camera_info + TF gets exactly what a node reading the YAML gets.

Images are read with OpenCV's IMREAD_GRAYSCALE, exactly like the offline runner, and stamps are the
dataset's nanoseconds, so a replay can reproduce run_vio bit for bit.
"""

import argparse
import csv
import pathlib
import sys

import cv2
import numpy as np
import rosbag2_py
import yaml
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_msgs.msg import TFMessage

CAMERA = 'camera'
IMU_FRAME = f'{CAMERA}_imu_frame'
LEFT_FRAME = f'{CAMERA}_left_ir_optical_frame'
RIGHT_FRAME = f'{CAMERA}_right_ir_optical_frame'


def stamp(ns: int) -> Time:
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def matrix(value) -> np.ndarray:
    a = np.array(value, dtype=float).reshape(-1)
    return a.reshape(4, 4)


def read_csv(path):
    with open(path) as f:
        return [r for r in csv.reader(f) if r and not r[0].startswith('#')]


def camera_info(cam: dict, model: str, width: int, height: int, frame: str, ns: int) -> CameraInfo:
    info = CameraInfo()
    info.header.stamp = stamp(ns)
    info.header.frame_id = frame
    info.width, info.height = width, height
    fx, fy, cx, cy = cam['fx'], cam['fy'], cam['cx'], cam['cy']
    info.distortion_model = 'equidistant' if model == 'pinhole-equidistant' else 'plumb_bob'
    info.d = [float(x) for x in cam.get('distortion', [0, 0, 0, 0])]
    info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return info


def transform(parent: str, child: str, T: np.ndarray, ns: int) -> TransformStamped:
    from scipy.spatial.transform import Rotation
    t = TransformStamped()
    t.header.stamp = stamp(ns)
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = T[:3, 3]
    q = Rotation.from_matrix(T[:3, :3]).as_quat()  # x, y, z, w
    (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
     t.transform.rotation.w) = q
    return t


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('dataset', type=pathlib.Path, help='folder containing mav0/')
    ap.add_argument('config', type=pathlib.Path, help='Kestrel config (camera calibration)')
    ap.add_argument('output', type=pathlib.Path, help='bag folder to create')
    ap.add_argument('--max-frames', type=int, default=0)
    a = ap.parse_args()

    cfg = yaml.safe_load(a.config.read_text())['camera']
    model, width, height = cfg.get('model', 'pinhole-radtan'), cfg['width'], cfg['height']
    mav = a.dataset / 'mav0'
    cam0 = {int(r[0]): r[1] for r in read_csv(mav / 'cam0' / 'data.csv')}
    cam1 = {int(r[0]): r[1] for r in read_csv(mav / 'cam1' / 'data.csv')}
    frames = sorted(set(cam0) & set(cam1))
    if a.max_frames:
        frames = frames[:a.max_frames]
    imu = [(int(r[0]), [float(x) for x in r[1:7]]) for r in read_csv(mav / 'imu0' / 'data.csv')]
    imu = [s for s in imu if frames[0] - 1_000_000_000 <= s[0] <= frames[-1] + 100_000_000]
    gt_file = mav / 'state_groundtruth_estimate0' / 'data.csv'
    if not gt_file.exists():
        gt_file = mav / 'mocap0' / 'data.csv'
    gt = [(int(r[0]), [float(x) for x in r[1:8]]) for r in read_csv(gt_file)] if gt_file.exists() else []

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(a.output), storage_id='mcap',
                                          storage_preset_profile='zstd_fast'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topics = {
        f'/{CAMERA}/left_ir/image_raw': 'sensor_msgs/msg/Image',
        f'/{CAMERA}/right_ir/image_raw': 'sensor_msgs/msg/Image',
        f'/{CAMERA}/left_ir/camera_info': 'sensor_msgs/msg/CameraInfo',
        f'/{CAMERA}/right_ir/camera_info': 'sensor_msgs/msg/CameraInfo',
        f'/{CAMERA}/gyro_accel/sample': 'sensor_msgs/msg/Imu',
        '/tf_static': 'tf2_msgs/msg/TFMessage',
        '/groundtruth/pose': 'geometry_msgs/msg/PoseStamped',
    }
    from rosbag2_py._storage import QoS  # the bag's own QoS type (Jazzy)
    static_qos = QoS(1).reliable().transient_local()
    for i, (name, kind) in enumerate(topics.items()):
        # /tf_static is latched (transient local), like a robot_state_publisher's static transforms.
        qos = [static_qos] if name == '/tf_static' else []
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=kind,
                                                     serialization_format='cdr',
                                                     offered_qos_profiles=qos))

    t0 = frames[0] - 1_000_000_000
    tf = TFMessage(transforms=[
        transform('base_link', IMU_FRAME, np.eye(4), t0),
        transform(IMU_FRAME, LEFT_FRAME, matrix(cfg['T_imu_left']), t0),
        transform(IMU_FRAME, RIGHT_FRAME, matrix(cfg['T_imu_right']), t0)])
    writer.write('/tf_static', serialize_message(tf), t0)

    # Merge all streams in time order (the order a live driver would publish them).
    events = [(ns, 'imu', v) for ns, v in imu] + [(ns, 'frame', None) for ns in frames]
    events += [(ns, 'gt', v) for ns, v in gt if frames[0] <= ns <= frames[-1]]
    events.sort(key=lambda e: (e[0], e[1] != 'imu'))  # IMU first at equal stamps
    for k, (ns, kind, v) in enumerate(events):
        if kind == 'imu':
            m = Imu()
            m.header.stamp = stamp(ns)
            m.header.frame_id = IMU_FRAME
            (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
             m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z) = v
            writer.write(f'/{CAMERA}/gyro_accel/sample', serialize_message(m), ns)
        elif kind == 'gt':
            m = PoseStamped()
            m.header.stamp = stamp(ns)
            m.header.frame_id = 'groundtruth'
            (m.pose.position.x, m.pose.position.y, m.pose.position.z) = v[0:3]
            (m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y,
             m.pose.orientation.z) = v[3:7]
            writer.write('/groundtruth/pose', serialize_message(m), ns)
        else:
            for side, cam, folder, frame, files in (
                    ('left', cfg['left'], 'cam0', LEFT_FRAME, cam0),
                    ('right', cfg['right'], 'cam1', RIGHT_FRAME, cam1)):
                img = cv2.imread(str(mav / folder / 'data' / files[ns]), cv2.IMREAD_GRAYSCALE)
                m = Image()
                m.header.stamp = stamp(ns)
                m.header.frame_id = frame
                m.height, m.width = img.shape
                m.encoding, m.step = 'mono8', img.shape[1]
                m.data = img.tobytes()
                writer.write(f'/{CAMERA}/{side}_ir/image_raw', serialize_message(m), ns)
                writer.write(f'/{CAMERA}/{side}_ir/camera_info',
                             serialize_message(camera_info(cam, model, width, height, frame, ns)),
                             ns)
        if k % 2000 == 0:
            print(f'{k}/{len(events)} messages', file=sys.stderr, flush=True)
    del writer
    print(f'{len(frames)} stereo frames, {len(imu)} IMU samples → {a.output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
