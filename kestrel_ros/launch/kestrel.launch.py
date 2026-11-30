# SPDX-License-Identifier: Apache-2.0
"""Start the Kestrel SLAM node.

    ros2 launch kestrel_ros kestrel.launch.py config:=/path/to/config.yaml

The camera driver (or a bag) must already be publishing. For the two common cases use
``gemini_335lg.launch.py`` (camera + SLAM) or ``bag.launch.py`` (replay). Every argument is
listed with ``ros2 launch kestrel_ros kestrel.launch.py --show-args``.
"""

import os
import sys

from launch import LaunchDescription

sys.path.insert(0, os.path.dirname(__file__))
import kestrel_launch_common as common  # noqa: E402


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(common.common_arguments() + common.node_arguments()
                             + [common.kestrel_node(), common.foxglove_bridge()])
