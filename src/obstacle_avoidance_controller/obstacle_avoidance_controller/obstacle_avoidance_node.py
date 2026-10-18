#!/usr/bin/env python3
"""
obstacle_avoidance_node.py

Reactive LiDAR-based obstacle avoidance:
  - Subscribes to /scan (sensor_msgs/msg/LaserScan).
  - Splits the scan into front / left / right sectors.
  - Publishes geometry_msgs/msg/TwistStamped on the relative topic
    "cmd_vel" (ROS 2 Jazzy's diff_drive_controller requires the stamped
    message type -- remap "cmd_vel" to your controller's real topic,
    e.g. /diff_drive_controller/cmd_vel, from the launch file).
  - Moves forward while the front sector is clear.
  - Stops and rotates in place toward whichever side (left/right) has
    more free space whenever the front sector reports an obstacle
    within `safe_distance`.
  - Resumes forward motion automatically once the front sector clears
    again (the control loop just re-evaluates every tick).
"""

import math

import rclpy
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ObstacleAvoidanceNode(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance_node')

        # ---------------- Parameters ----------------
        # Overridable from config/obstacle_avoidance.yaml, or live via
        # `ros2 param set /obstacle_avoidance_node <name> <value>`.
        self.declare_parameter('safe_distance', 0.6)        # m   - stop/turn threshold in front
        self.declare_parameter('linear_speed', 0.18)         # m/s - forward speed when clear
        self.declare_parameter('angular_speed', 0.6)          # rad/s - turn speed while avoiding
        self.declare_parameter('front_angle_range', 60.0)     # deg - TOTAL width of the front sector
        self.declare_parameter('side_angle_range', 75.0)      # deg - width of each side sector
        self.declare_parameter('control_rate', 10.0)          # Hz  - control loop frequency
        self.declare_parameter('frame_id', 'base_link')       # header.frame_id for TwistStamped

        self.safe_distance = self.get_parameter('safe_distance').value
        self.linear_speed = self.get_parameter('linear_speed').value
        self.angular_speed = self.get_parameter('angular_speed').value
        self.front_half_width = math.radians(self.get_parameter('front_angle_range').value) / 2.0
        self.side_span = math.radians(self.get_parameter('side_angle_range').value)
        control_rate = self.get_parameter('control_rate').value
        self.frame_id = self.get_parameter('frame_id').value

        self.add_on_set_parameters_callback(self._on_parameter_change)

        # ---------------- State ----------------
        self._latest_scan = None
        self._state = 'FORWARD'  # 'FORWARD' or 'AVOIDING', only used for logging

        # ---------------- ROS I/O ----------------
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self._scan_callback, qos_profile_sensor_data)
        # Relative topic name ("cmd_vel", no leading slash) so the launch
        # file can remap it to whatever the active controller expects.
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.timer = self.create_timer(1.0 / control_rate, self._control_loop)

        self.get_logger().info(
            'obstacle_avoidance_node started '
            f'(safe_distance={self.safe_distance:.2f} m, '
            f'linear_speed={self.linear_speed:.2f} m/s, '
            f'angular_speed={self.angular_speed:.2f} rad/s, '
            f'front_angle_range={math.degrees(self.front_half_width * 2):.0f} deg)'
        )

    # ------------------------------------------------------------------
    def _on_parameter_change(self, params):
        """Let safe_distance / speeds / sector widths be tuned live."""
        for param in params:
            if param.name == 'safe_distance':
                self.safe_distance = param.value
            elif param.name == 'linear_speed':
                self.linear_speed = param.value
            elif param.name == 'angular_speed':
                self.angular_speed = param.value
            elif param.name == 'front_angle_range':
                self.front_half_width = math.radians(param.value) / 2.0
            elif param.name == 'side_angle_range':
                self.side_span = math.radians(param.value)
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------
    def _scan_callback(self, msg):
        self._latest_scan = msg

    # ------------------------------------------------------------------
    def _sector_min(self, scan, lo_angle, hi_angle):
        """Minimum valid range within [lo_angle, hi_angle] (radians, scan frame).

        Returns scan.range_max (treated as "clear") if the sector has no
        valid readings at all.
        """
        n = len(scan.ranges)
        if n == 0 or scan.angle_increment == 0.0:
            return scan.range_max

        lo_idx = int(math.floor((lo_angle - scan.angle_min) / scan.angle_increment))
        hi_idx = int(math.ceil((hi_angle - scan.angle_min) / scan.angle_increment))
        lo_idx = max(0, min(n - 1, lo_idx))
        hi_idx = max(0, min(n - 1, hi_idx))
        if hi_idx < lo_idx:
            lo_idx, hi_idx = hi_idx, lo_idx

        best = scan.range_max
        for r in scan.ranges[lo_idx:hi_idx + 1]:
            if math.isfinite(r) and scan.range_min <= r <= scan.range_max and r < best:
                best = r
        return best

    # ------------------------------------------------------------------
    def _control_loop(self):
        scan = self._latest_scan
        cmd = TwistStamped()
        cmd.header.frame_id = self.frame_id

        if scan is None:
            # No LiDAR data yet -- stay stopped rather than drive blind.
            cmd.header.stamp = self.get_clock().now().to_msg()
            self.cmd_pub.publish(cmd)
            return

        front_min = self._sector_min(scan, -self.front_half_width, self.front_half_width)

        if front_min > self.safe_distance:
            self._set_state('FORWARD')
            cmd.twist.linear.x = self.linear_speed
            cmd.twist.angular.z = 0.0
        else:
            self._set_state('AVOIDING')

            left_min = self._sector_min(
                scan, self.front_half_width, self.front_half_width + self.side_span)
            right_min = self._sector_min(
                scan, -(self.front_half_width + self.side_span), -self.front_half_width)

            turn_left = left_min >= right_min
            cmd.twist.linear.x = 0.0
            cmd.twist.angular.z = self.angular_speed if turn_left else -self.angular_speed

            self.get_logger().info(
                f'obstacle at {front_min:.2f} m -> turning '
                f'{"left" if turn_left else "right"} '
                f'(left clearance={left_min:.2f} m, right clearance={right_min:.2f} m)',
                throttle_duration_sec=1.0,
            )

        cmd.header.stamp = self.get_clock().now().to_msg()
        self.cmd_pub.publish(cmd)

    # ------------------------------------------------------------------
    def _set_state(self, new_state):
        if new_state != self._state:
            self.get_logger().info(f'state change: {self._state} -> {new_state}')
            self._state = new_state


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop = TwistStamped()
        stop.header.frame_id = node.frame_id
        stop.header.stamp = node.get_clock().now().to_msg()
        node.cmd_pub.publish(stop)  # send a final stop command
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
