# SPDX-License-Identifier: Apache-2.0
"""Orbbec Gemini 335Lg + Kestrel SLAM, live.

    docker compose run --rm slam                                  # defaults below
    docker compose run --rm slam laser_mode:=interleave foxglove:=true
    docker compose run --rm slam calibration:=yaml config_file:=/ws/src/kestrel_slam/kestrel_ros/config/<serial>.yaml

* The driver is configured as by the capture tool (stereo IR 848x480 @ 30 Hz, fused IMU at
  200 Hz, hardware frame sync, global time domain), so a live run sees what a recording sees.
* Calibration: ``camera_info`` (default) uses the driver's factory intrinsics and TF extrinsics;
  after a Kalibr calibration (data D1/D2) use ``calibration:=yaml`` with your file.
* The camera mount: ``base_link → camera_link`` from the ``mount_*`` arguments (metres,
  radians), unless the robot's URDF already publishes it (``publish_mount:=false``).
* ``laser_mode:=interleave``: the projector alternates; Kestrel tracks on laser-off frames only
  (per-frame metadata). ``on`` is not suitable for tracking (the dots move with the camera).
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from kestrel_capture.exposure import EXPOSURE_ARGUMENTS, driver_exposure_arguments

sys.path.insert(0, os.path.dirname(__file__))
import kestrel_launch_common as common  # noqa: E402

LIVE_DEFAULTS = {
    'calibration': 'camera_info',
    'reliable_input': 'false',  # accept the driver's QoS whatever it is
}

CAMERA_ARGUMENTS = [
    ('resolution', '848x480', 'IR resolution: 640x400, 848x480 or 1280x800.'),
    ('fps', '30', 'IR frame rate.'),
    ('imu_rate', '200hz', 'IMU rate (gyro and accel).'),
    ('laser_mode', 'off', 'IR projector: off | interleave.'),
    ('serial_number', '', 'Pick a specific camera when several are connected.'),
    ('publish_mount', 'true', 'Publish base_link → camera_link from the mount_* arguments.'),
    ('mount_x', '0.0', ''), ('mount_y', '0.0', ''), ('mount_z', '0.0', ''),
    ('mount_roll', '0.0', ''), ('mount_pitch', '0.0', ''), ('mount_yaw', '0.0', ''),
]


def _camera(ctx):
    get = lambda name: LaunchConfiguration(name).perform(ctx)  # noqa: E731
    width, height = get('resolution').lower().split('x')
    laser = get('laser_mode')
    if laser not in ('off', 'interleave'):
        raise RuntimeError(f"laser_mode must be off|interleave for SLAM, got '{laser}'")
    args = {
        'camera_name': 'camera',
        'enable_left_ir': 'true', 'enable_right_ir': 'true',
        'left_ir_width': width, 'left_ir_height': height, 'left_ir_fps': get('fps'),
        'right_ir_width': width, 'right_ir_height': height, 'right_ir_fps': get('fps'),
        'left_ir_format': 'Y8', 'right_ir_format': 'Y8',
        **driver_exposure_arguments(get),   # same IR exposure options as the capture tool
        'enable_depth': 'false', 'enable_point_cloud': 'false', 'enable_color': 'false',
        'enable_accel': 'true', 'enable_gyro': 'true', 'enable_sync_output_accel_gyro': 'true',
        'accel_rate': get('imu_rate'), 'gyro_rate': get('imu_rate'),
        'accel_range': '4g', 'gyro_range': '1000dps',
        'enable_frame_sync': 'true', 'time_domain': 'global',
        'publish_tf': 'true', 'tf_publish_rate': '0.0', 'enable_publish_extrinsic': 'true',
        'enable_laser': 'false' if laser == 'off' else 'true',
        'interleave_frame_enable': 'true' if laser == 'interleave' else 'false',
        'interleave_ae_mode': 'laser', 'interleave_skip_enable': 'false',
    }
    if get('serial_number'):
        args['serial_number'] = get('serial_number')
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('orbbec_camera'), 'launch',
            'gemini_330_series.launch.py')),
        launch_arguments=args.items())
    extra = {}
    if laser == 'interleave' and not get('laser_metadata'):
        extra['laser_metadata'] = '/camera/left_ir/metadata'
    return [driver, common.kestrel_node(extra_parameters=extra)]


def generate_launch_description() -> LaunchDescription:
    args = common.common_arguments()
    for a in common.node_arguments():
        if a.name in LIVE_DEFAULTS:
            a = DeclareLaunchArgument(a.name, default_value=LIVE_DEFAULTS[a.name],
                                      description=a.description)
        args.append(a)
    args += [DeclareLaunchArgument(n, default_value=d, description=desc)
             for n, d, desc in CAMERA_ARGUMENTS + EXPOSURE_ARGUMENTS]
    mount = Node(
        package='tf2_ros', executable='static_transform_publisher', name='camera_mount',
        arguments=['--x', LaunchConfiguration('mount_x'), '--y', LaunchConfiguration('mount_y'),
                   '--z', LaunchConfiguration('mount_z'),
                   '--roll', LaunchConfiguration('mount_roll'),
                   '--pitch', LaunchConfiguration('mount_pitch'),
                   '--yaw', LaunchConfiguration('mount_yaw'),
                   '--frame-id', LaunchConfiguration('base_frame'),
                   '--child-frame-id', 'camera_link'],
        condition=IfCondition(LaunchConfiguration('publish_mount')))
    return LaunchDescription(args + [mount, OpaqueFunction(function=_camera),
                                     common.foxglove_bridge()])
