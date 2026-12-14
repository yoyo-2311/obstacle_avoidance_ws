import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class StampVelocity(Node):
    def __init__(self):
        super().__init__('stamp_velocity')
        self.publisher = self.create_publisher(TwistStamped, 'cmd_vel_stamped', 10)
        self.create_subscription(Twist, 'cmd_vel', self.forward_command, 10)

    def forward_command(self, command):
        stamped = TwistStamped()
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.header.frame_id = 'base_link'
        stamped.twist = command
        self.publisher.publish(stamped)


def main(args=None):
    rclpy.init(args=args)
    node = StampVelocity()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
