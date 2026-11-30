# SPDX-License-Identifier: Apache-2.0
"""Replay a recording through Kestrel.

    ros2 launch kestrel_ros bag.launch.py bag:=/data/bags/ci_tumvi_room1_40s \\
        config_file:=/ws/src/kestrel_slam/kestrel_core/config/tumvi_512.yaml foxglove:=true

* The bag plays with ``--clock`` and the node uses simulated time, so TF lookups and Foxglove's
  timeline follow the recording.
* ``deterministic`` (default here): loop closure runs inline and no frame is dropped, so the
  results equal ``run_vio`` on the same data (``tools/ros_replay_check.py``). Use ``rate`` < 1 if
  the machine cannot keep up in real time; the results do not depend on it.
* With ``output_dir`` the node writes run_vio's result files when the bag ends; the launch then
  shuts down by itself.
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler,
                            TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, os.path.dirname(__file__))
import kestrel_launch_common as common  # noqa: E402

REPLAY_DEFAULTS = {
    'deterministic': 'true',
    'odom_source': 'frame',     # replays may run slower than real time
    'exit_after_idle_s': '3.0',  # the node stops (and writes its results) when the bag ends
}


def generate_launch_description() -> LaunchDescription:
    args = [DeclareLaunchArgument('bag', description='Bag folder to play.'),
            DeclareLaunchArgument('rate', default_value='1.0', description='Playback rate.'),
            DeclareLaunchArgument('start_delay_s', default_value='3.0',
                                  description='Wait for the node before playing.')]
    args += [a for a in common.common_arguments() if a.name != 'use_sim_time']
    args.append(DeclareLaunchArgument('use_sim_time', default_value='true'))
    for a in common.node_arguments():
        if a.name in REPLAY_DEFAULTS:
            a = DeclareLaunchArgument(a.name, default_value=REPLAY_DEFAULTS[a.name],
                                      description=a.description)
        args.append(a)
    node = common.kestrel_node()
    play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', LaunchConfiguration('bag'), '--clock', '100',
             '--rate', LaunchConfiguration('rate'), '--disable-keyboard-controls',
             # Never drop: the node subscribes reliably with deep queues.
             '--read-ahead-queue-size', '2000',
             # Deep reliable histories: no message lost when the node is briefly starved
             # (config/replay_qos.yaml explains).
             '--qos-profile-overrides-path',
             os.path.join(get_package_share_directory('kestrel_ros'), 'config',
                          'replay_qos.yaml')],
        output='screen')
    return LaunchDescription(args + [
        node, common.foxglove_bridge(),
        TimerAction(period=LaunchConfiguration('start_delay_s'), actions=[play]),
        # The node exits after the bag (exit_after_idle_s): end the whole launch with it.
        RegisterEventHandler(OnProcessExit(target_action=node,
                                           on_exit=[EmitEvent(event=Shutdown())])),
    ])
