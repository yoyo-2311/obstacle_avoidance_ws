# ROS 2 Autonomous Mobile Robot with Obstacle Avoidance

A differential-drive robot simulated in Gazebo that drives through a model of the Edges For Training Academy building without human input. A 2D LiDAR feeds a reactive controller that stops when an obstacle is close ahead, turns toward the side with more free space, and continues driving. The project is built on ROS 2 Jazzy, Gazebo Harmonic, and `ros2_control`, and is tested in simulation only.

![Robot in the Edges Academy world](docs/images/gazebo_edges_world.png)

## Overview

The workspace contains four ROS 2 packages: a robot description (URDF/Xacro), a Gazebo world, a bringup package with launch files and controller configuration, and a Python node that implements obstacle avoidance. Wheel control goes through `ros2_control` (`gz_ros2_control` and `diff_drive_controller`), so the robot is commanded using standard ROS 2 control interfaces.

The avoidance behavior is purely reactive. It uses only the current LiDAR scan; there is no mapping, localization, or path planning.

## Features

- Robot model in URDF/Xacro with a chassis, two drive wheels, a caster, and a LiDAR, including mass and inertia for each link
- Differential-drive control with `diff_drive_controller` and `joint_state_broadcaster` through `gz_ros2_control`
- Simulated 360° LiDAR (360 samples, 10 Hz, 10 m maximum range) published on `/scan`
- Gazebo world of the academy building with visual and collision geometry
- Autonomous obstacle avoidance with parameters in a YAML file that can be adjusted at runtime
- Keyboard teleoperation using `teleop_twist_keyboard`
- RViz configuration showing the robot model, LiDAR scan, TF frames, and odometry
- Optional browser dashboard for live telemetry and parameter tuning (see [Web Dashboard](#optional-web-dashboard))

## Technologies

ROS 2 Jazzy, Gazebo Harmonic (`gz-sim`), `ros_gz_sim`, `ros_gz_bridge`, `ros2_control`, `gz_ros2_control`, `diff_drive_controller`, `joint_state_broadcaster`, `robot_state_publisher`, URDF/Xacro, SDF, RViz 2, Python (`rclpy`), and `colcon`.

## Project Structure

```text
.
├── src/
│   ├── obstacle_robot_description/      Robot URDF/Xacro and simulation configuration
│   ├── edges_academy_world/             Gazebo world and building mesh
│   ├── obstacle_robot_bringup/          Launch files, controllers, and RViz configuration
│   └── obstacle_avoidance_controller/   Obstacle avoidance node and parameters
├── tools/
│   └── obstacle_robot_console.html      Optional browser dashboard
├── docs/
│   └── images/
├── .gitignore
├── LICENSE
└── README.md
```

| Package | Build type | Purpose |
|---|---|---|
| `obstacle_robot_description` | `ament_cmake` | Robot model: `base_footprint`, `base_link`, wheels, caster, and `lidar_link` |
| `edges_academy_world` | `ament_cmake` | `edges_academy.world` and the `edges_center` mesh |
| `obstacle_robot_bringup` | `ament_cmake` | `sim_robot.launch.py`, `autonomous_robot.launch.py`, controller and RViz configuration |
| `obstacle_avoidance_controller` | `ament_python` | `obstacle_avoidance_node` |

## Prerequisites

Target platform: Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic.

Install the required packages:

```bash
sudo apt update
sudo apt install \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-rviz2
```

Keep the workspace path free of spaces (for example, `~/obstacle_avoidance_ws`). Gazebo's launch tooling may fail when paths containing spaces are passed through shell commands without proper quoting.

## Installation and Build

Clone this repository to `~/obstacle_avoidance_ws`, then build the workspace:

```bash
cd ~/obstacle_avoidance_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Running the Simulation

Source the workspace in every terminal. To start Gazebo, the robot, the controllers, the LiDAR bridge, and RViz without the autonomous node:

```bash
ros2 launch obstacle_robot_bringup sim_robot.launch.py
```

The robot spawns at `(5.255, -0.223)` inside the building. To change this, edit the `-x` and `-y` arguments of the `create` node in `sim_robot.launch.py`.

## Autonomous Obstacle Avoidance

Launch the autonomous simulation:

```bash
ros2 launch obstacle_robot_bringup autonomous_robot.launch.py
```

This runs the same simulation and starts `obstacle_avoidance_node` after a fixed 10-second delay, allowing the controllers to initialize first.

On every control tick (10 Hz by default), the node:

1. Splits the latest `/scan` into front, left, and right sectors around the robot's heading.
2. Drives forward at `linear_speed` while the nearest point in the front sector is farther than `safe_distance`.
3. Otherwise, stops and rotates in place at `angular_speed` toward the side with the larger minimum distance.

Because the decision is recomputed every tick, forward motion resumes as soon as the front sector is clear. The node logs a message when it switches between `FORWARD` and `AVOIDING`.

| Parameter | Default | Description |
|---|---:|---|
| `safe_distance` | 0.6 m | Front distance that triggers stopping and turning |
| `linear_speed` | 0.18 m/s | Forward speed |
| `angular_speed` | 0.6 rad/s | In-place turning speed |
| `front_angle_range` | 60° | Total width of the front sector |
| `side_angle_range` | 75° | Width of each side sector |
| `control_rate` | 10 Hz | Command publishing rate |
| `frame_id` | `base_link` | Frame ID used in the command message header |

Defaults are stored in `src/obstacle_avoidance_controller/config/obstacle_avoidance.yaml`. Parameters can also be changed while the node runs:

```bash
ros2 param set /obstacle_avoidance_node linear_speed 0.4
ros2 param set /obstacle_avoidance_node safe_distance 0.8
```

## Keyboard Teleoperation

Start `sim_robot.launch.py`, then open another terminal:

```bash
source ~/obstacle_avoidance_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p stamped:=true -r cmd_vel:=/diff_drive_controller/cmd_vel
```

On Jazzy, `diff_drive_controller` accepts `geometry_msgs/msg/TwistStamped` on its command topic. The `stamped:=true` parameter makes teleoperation publish that message type, and the remapping sends it to the controller's topic.

Do not run keyboard teleoperation and the autonomous node simultaneously, since both publish velocity commands to the same controller.

## ROS 2 Topics and Interfaces

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo to ROS via `ros_gz_bridge` | Subscribed to by the avoidance node |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo to ROS via `ros_gz_bridge` | Simulation time |
| `/diff_drive_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Avoidance node or teleoperation to controller | The node publishes on the relative name `cmd_vel`, remapped in its launch file |
| `/diff_drive_controller/odom` | `nav_msgs/msg/Odometry` | Controller output | Used for odometry visualization |
| `/joint_states` | `sensor_msgs/msg/JointState` | Joint state broadcaster output | Joint states |
| `/tf` | `tf2_msgs/msg/TFMessage` | Controller and `robot_state_publisher` | Includes the robot's transform tree |

The odometry transform is published as `odom → base_footprint` (`base_frame_id: base_footprint` in `diff_drive_controller.yaml`).

## Simulation World

`edges_academy.world` contains a ground plane and a static model, `edges_center`, that loads `edges_center.obj` for both visual and collision geometry. The mesh is referenced using `model://edges_center/...`.

The launch configuration appends the installed `models/` directory of `edges_academy_world` to `GZ_SIM_RESOURCE_PATH`, allowing Gazebo to locate the model without relying on a hard-coded absolute path.

## Optional Web Dashboard

`tools/obstacle_robot_console.html` is a standalone browser page that displays the live LiDAR scan, behavior state, clearance per sector, commanded velocity, and odometry trail. It can also change `safe_distance`, `linear_speed`, and `angular_speed` at runtime.

The dashboard subscribes to existing topics and calls the node's parameter services through `rosbridge`.

Install and start the bridge:

```bash
sudo apt install ros-jazzy-rosbridge-server
source /opt/ros/jazzy/setup.bash
source ~/obstacle_avoidance_ws/install/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

Open the HTML file in a browser and press **Connect**, using `ws://localhost:9090`. The page itself does not require an internet connection.

## Troubleshooting

| Symptom | Check |
|---|---|
| `Velocity command timed out` and the robot does not move | Confirm that a `TwistStamped` message is published on `/diff_drive_controller/cmd_vel` using `ros2 topic info /diff_drive_controller/cmd_vel --verbose`. |
| Robot does not appear in Gazebo | Run `xacro src/obstacle_robot_description/urdf/obstacle_robot.urdf.xacro`, inspect any errors, and check that the workspace path contains no spaces. |
| Building is missing | Rebuild the workspace and check `find install/edges_academy_world -name edges_center.obj`. |
| `/scan` is empty | Check `ros2 node list` for the bridge and run `ros2 topic hz /scan`. |
| Nodes do not discover each other with the network disabled | Try `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` in every terminal. |

## Limitations

- Simulation only; the project has not been tested on physical hardware.
- Reactive obstacle avoidance only: no mapping, localization, global path planning, or goal navigation.
- Obstacles are detected only in the front, left, and right sectors of a 2D scan; there is no rear detection.
- The autonomous node starts after a fixed 10-second delay rather than waiting for the controllers to report that they are active.
- The world is static and contains no moving obstacles.

## Author and Contact

- **Author:** Youssef Sameh
- **Email:** yoyosameh11@gmail.com
- **GitHub:** [yoyo-2311](https://github.com/yoyo-2311)

## License

Released under the MIT License. See [LICENSE](LICENSE) for details.
