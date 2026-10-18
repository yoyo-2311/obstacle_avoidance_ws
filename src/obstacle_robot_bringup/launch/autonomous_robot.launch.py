#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    bringup_share = get_package_share_directory('obstacle_robot_bringup')
    avoidance_share = get_package_share_directory('obstacle_avoidance_controller')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'sim_robot.launch.py')
        )
    )

    avoidance = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(avoidance_share, 'launch', 'obstacle_avoidance.launch.py')
        )
    )

    delayed_avoidance = TimerAction(period=10.0, actions=[avoidance])

    return LaunchDescription([sim, delayed_avoidance])
