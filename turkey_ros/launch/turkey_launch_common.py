# SPDX-License-Identifier: Apache-2.0
"""Shared pieces of Turkey's launch files (arguments, the node, foxglove_bridge)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# (name, default, description, type) — every one becomes a node parameter.
NODE_ARGUMENTS = [
    ('config_file', os.path.join(get_package_share_directory('turkey_ros'), 'config',
                                 'gemini_335lg.yaml'), 'Turkey YAML configuration.', str),
    ('calibration', 'yaml', "Camera calibration from the config ('yaml') or from the driver's "
     "camera_info + TF ('camera_info').", str),
    ('left_image', '/camera/left_ir/image_raw', 'Left IR image topic.', str),
    ('right_image', '/camera/right_ir/image_raw', 'Right IR image topic.', str),
    ('left_info', '/camera/left_ir/camera_info', 'Left camera_info (calibration:=camera_info).', str),
    ('right_info', '/camera/right_ir/camera_info', 'Right camera_info.', str),
    ('imu', '/camera/gyro_accel/sample', 'IMU topic (gyro + accel in one message).', str),
    ('mask', '', 'Optional mask topic (mono8, non-zero = ignore), e.g. people from a segmenter.',
     str),
    ('laser_metadata', '', 'Orbbec metadata topic of the left IR stream; laser-on frames are '
     'skipped (interleave mode), e.g. /camera/left_ir/metadata.', str),
    ('laser_metadata_key', 'frame_laser_power', 'JSON field that is non-zero on laser-on frames.',
     str),
    ('map_frame', 'map', 'REP-105 map frame.', str),
    ('odom_frame', 'odom', 'REP-105 odom frame.', str),
    ('base_frame', 'base_link', 'Robot base frame; base_link → IMU is looked up in TF.', str),
    ('odom_source', 'imu', "Publish /odom + TF odom → base_link at the IMU rate ('imu') or the "
     "frame rate ('frame').", str),
    ('reliable_input', 'true', 'Subscribe reliably (bags); false for best-effort drivers.', bool),
    ('transient_local_input', 'false', 'Replays: subscribe transient_local, so messages the player '
     'sent before matching this node still arrive (needs config/replay_qos.yaml).', bool),
    ('deterministic', 'false', 'Replay mode: loop closure inline, never drop frames (identical to '
     'run_vio).', bool),
    ('max_queue_frames', '10', 'Live: drop the oldest frames beyond this backlog.', int),
    ('imu_wait_s', '-1.0', 'Wait for IMU this far past a frame before processing it (< 0: 0.02 s '
     'in deterministic mode, as run_vio delivers it; 0 live).', float),
    ('covariance_period_s', '0.5', 'Recompute the odometry covariance this often (0: off; '
     '/odom then reports it as unknown).', float),
    ('map_period_s', '2.0', 'Publish map, voxels, grid and graph at most this often.', float),
    ('load_map', '', 'Map to load at start-up (relocalize in it).', str),
    ('localization_only', 'false', 'With load_map: the map is frozen; the robot only localizes in it '
     '(no map updates, save_map refuses).', bool),
    ('map_save_path', '/data/maps/turkey_map.yml.gz', 'Default path for ~/save_map.', str),
    ('save_map_on_exit', 'false', 'Save the map to map_save_path on shutdown.', bool),
    ('output_dir', '', "Write run_vio's result files here on shutdown (estimate.tum, ...).", str),
    ('exit_after_idle_s', '0.0', 'Shut down after this long without input (0 = never).', float),
    ('start_player_service', '', 'Replays: resume this paused bag player once it and every input '
     'topic are discovered (bag.launch.py sets it).', str),
    ('start_timeout_s', '30.0', 'Replays: give up (with an error) if the player is not '
     'discovered, or no input arrives, within this long.', float),
]


def node_arguments():
    return [DeclareLaunchArgument(name, default_value=default, description=desc)
            for name, default, desc, _ in NODE_ARGUMENTS]


def turkey_node(extra_parameters=None, **kwargs) -> Node:
    params = {name: ParameterValue(LaunchConfiguration(name), value_type=kind)
              for name, _, _, kind in NODE_ARGUMENTS}
    params['use_sim_time'] = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    params.update(extra_parameters or {})
    return Node(package='turkey_ros', executable='turkey_node', name='turkey', output='screen',
                parameters=[params],
                arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
                **kwargs)


def common_arguments():
    return [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('foxglove', default_value='false',
                              description='Also start foxglove_bridge on port 8765.'),
    ]


def foxglove_bridge():
    return IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(
            get_package_share_directory('foxglove_bridge'), 'launch',
            'foxglove_bridge_launch.xml')),
        launch_arguments={'port': '8765', 'use_sim_time': LaunchConfiguration('use_sim_time')}
        .items(),
        condition=IfCondition(LaunchConfiguration('foxglove')))
