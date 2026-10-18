#!/usr/bin/env python3
"""
obstacle_avoidance.launch.py

Starts just the obstacle_avoidance_node with its YAML parameters.
Can be run standalone against any running simulation that publishes
/scan and accepts /cmd_vel, or included from autonomous_robot.launch.py.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('obstacle_avoidance_controller'),
        'config',
        'obstacle_avoidance.yaml',
    )

    obstacle_avoidance_node = Node(
        package='obstacle_avoidance_controller',
        executable='obstacle_avoidance_node',
        name='obstacle_avoidance_node',
        output='screen',
        parameters=[config, {'use_sim_time': True}],
        # Command topic of diff_drive_controller (TwistStamped on Jazzy).
        remappings=[('cmd_vel', '/diff_drive_controller/cmd_vel')],
    )

    return LaunchDescription([obstacle_avoidance_node])
