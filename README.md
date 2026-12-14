# ROS 2 Obstacle Avoidance in the Edges Academy World

A differential-drive robot uses a simulated 2D LiDAR to avoid obstacles inside the Edges For Training Academy building. The project uses ROS 2 Jazzy, Gazebo Harmonic, and `ros2_control`.

![Robot in the Edges Academy world](docs/images/gazebo_edges_world.png)

## Demo video

[Download the obstacle avoidance demo](docs/videos/Obstacle_avoidance_video.webm?raw=true).

## Build and run

Use Ubuntu 24.04 with ROS 2 Jazzy, `rosdep`, and `colcon` installed. Keep the workspace path free of spaces. From the workspace root, run:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch obstacle_robot_bringup autonomous_robot.launch.py
```

If rosdep is new on your machine, run `sudo rosdep init` once, then `rosdep update` as your regular user. Gazebo and RViz open when the launch starts. The robot spawns at `(5.255, -0.223)`, and the avoidance node starts after a 10-second delay.

## How the robot avoids obstacles

Gazebo simulates a 360° LiDAR and bridges its readings to ROS on `/scan`. The Python node checks the nearest valid reading in the front 60° of the scan. If the front is clear, it drives forward at 0.18 m/s. At 0.60 m or closer, it compares the nearest readings in the left and right sectors and turns in place toward the side with more clearance. It resumes forward motion when the front clears.

The node publishes `geometry_msgs/msg/Twist` on `/cmd_vel`. The simulation stamps those commands and forwards them to the Jazzy drive controller on `/diff_drive_controller/cmd_vel`. The drive controller moves the wheels and publishes odometry on `/diff_drive_controller/odom`. This is reactive obstacle avoidance in simulation.

| Package | Purpose |
| --- | --- |
| `edges_academy_world` | Edges world and building mesh |
| `obstacle_robot_description` | Robot Xacro model and LiDAR |
| `obstacle_robot_bringup` | Launch files, drive controller settings, and RViz |
| `obstacle_avoidance_controller` | Python avoidance node and its parameters |

The behavior settings are in `src/obstacle_avoidance_controller/config/obstacle_avoidance.yaml`. In a second terminal, source ROS and the workspace setup files, then use `ros2 topic hz /scan` or `ros2 topic echo /cmd_vel` to inspect the running simulation.

RViz displays the LiDAR scan on `/scan`. The launch file connects Gazebo's scan frame to the robot's `lidar_link` with a static transform.

## Keyboard control

Launch `sim_robot.launch.py` instead of `autonomous_robot.launch.py`. From a second terminal with ROS and the workspace sourced, run:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p stamped:=false
```

Use one velocity command source at a time.

## Optional dashboard

Install `ros-jazzy-rosbridge-server`, then run `ros2 launch rosbridge_server rosbridge_websocket_launch.xml`. Open `tools/obstacle_robot_console.html` in a browser and connect to `ws://localhost:9090`. The dashboard shows LiDAR, odometry, and `/cmd_vel` commands. Use `autonomous_robot.launch.py` for live parameter tuning and `sim_robot.launch.py` for manual driving from the dashboard.

## Credits and license

Course project by Youssef Sameh. The MIT [license](LICENSE) covers the original project source code.
