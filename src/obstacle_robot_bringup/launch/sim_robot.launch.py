#!/usr/bin/env python3
"""
sim_robot.launch.py

Brings up the simulation stack only (no autonomous behaviour):
  1. Starts gz-sim with the Edges Academy world.
  2. Publishes robot_description (xacro -> URDF) via robot_state_publisher.
  3. Spawns the robot into the running world.
  4. Bridges /scan and /clock from gz-sim into ROS 2.
  5. Loads + activates joint_state_broadcaster then diff_drive_controller,
     each gated on the previous step actually finishing (event handlers),
     because the controller_manager isn't ready the instant Gazebo starts.
  6. Opens RViz with the saved config.

After this launch file, drive the robot manually with:
  ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args -p stamped:=false
before trusting the autonomous_robot.launch.py behaviour.

NOTE: keep this workspace's path free of spaces (e.g. ~/obstacle_avoidance_ws,
not "~/Downloads/obstacle_avoidance_ws _V2"). Most ROS 2 / Gazebo tooling
(including the gz-sim launch include used below) shells out to external
processes and does not reliably handle spaces in paths.
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_description = get_package_share_directory('obstacle_robot_description')
    pkg_bringup = get_package_share_directory('obstacle_robot_bringup')
    pkg_world = get_package_share_directory('edges_academy_world')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(pkg_description, 'urdf', 'obstacle_robot.urdf.xacro')
    world_file = os.path.join(pkg_world, 'worlds', 'edges_academy.world')
    rviz_config = os.path.join(pkg_bringup, 'config', 'rviz_config.rviz')

    robot_description = xacro.process_file(xacro_file).toxml()


    world_models_dir = os.path.join(pkg_world, 'models')
    existing_resource_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    resource_path = (
        world_models_dir if not existing_resource_path
        else existing_resource_path + os.pathsep + world_models_dir
    )
    set_gz_resource_path = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path)

    # 1. Gazebo (gz-sim) with the academy world, running.
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r ', world_file]}.items(),
    )

    # 2. robot_state_publisher: turns robot_description into TF + publishes
    #    it on the /robot_description topic used both by RViz and by "create".
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    # 3. Spawn the robot at an open position inside the building.
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'obstacle_robot',
            '-x', '5.255', '-y', '-0.223', '-z', '0.05',
        ],
    )

    # 4. Bridge /scan and /clock from gz-sim into ROS 2. The command and
    #    odometry topics are native ROS 2 topics of diff_drive_controller
    #    and need no bridge.
    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
    )

    lidar_transform = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--frame-id', 'lidar_link',
            '--child-frame-id', 'obstacle_robot/base_footprint/lidar_sensor',
        ],
    )

    velocity_adapter = Node(
        package='obstacle_avoidance_controller',
        executable='stamp_velocity',
        parameters=[{'use_sim_time': True}],
        remappings=[('cmd_vel_stamped', '/diff_drive_controller/cmd_vel')],
    )

    # 5. Controller spawners, chained so each starts only once the previous
    #    one has actually finished loading/activating.
    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller'],
        output='screen',
    )

    delayed_jsb_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[jsb_spawner],
        )
    )

    delayed_diff_drive_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=jsb_spawner,
            on_exit=[diff_drive_spawner],
        )
    )

    # 6. RViz.
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        set_gz_resource_path,
        gz_sim,
        robot_state_publisher,
        spawn_entity,
        bridge_node,
        lidar_transform,
        velocity_adapter,
        delayed_jsb_spawner,
        delayed_diff_drive_spawner,
        rviz_node,
    ])
