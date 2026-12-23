# SPDX-FileCopyrightText: 2026 Masaharu Watanabe
# SPDX-License-Identifier: BSD-3-Clause
import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int64


class OdometryCalculator(Node):

    def __init__(self):
        super().__init__('odometry_node')

        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.30)
        self.declare_parameter('ticks_per_revolution', 360)

        self.wheel_radius = self.get_parameter(
            'wheel_radius').value
        self.wheel_separation = self.get_parameter(
            'wheel_separation').value
        self.ticks_per_revolution = self.get_parameter(
            'ticks_per_revolution').value

        if (self.wheel_radius <= 0
                or self.wheel_separation <= 0
                or self.ticks_per_revolution <= 0):
            raise ValueError('Parameters must be positive.')

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        self.current_left = None
        self.current_right = None
        self.previous_left = None
        self.previous_right = None
        self.previous_time = None

        self.left_updated = False
        self.right_updated = False

        self.left_sub = self.create_subscription(
            Int64, '/left_encoder',
            self.left_callback, 10
        )

        self.right_sub = self.create_subscription(
            Int64, '/right_encoder',
            self.right_callback, 10
        )

        self.odom_pub = self.create_publisher(
            Odometry, '/odom', 10
        )

        self.get_logger().info(
            'Odometry calculator started.'
        )

    def left_callback(self, msg):
        self.current_left = msg.data
        self.left_updated = True
        self.calculate_odometry()

    def right_callback(self, msg):
        self.current_right = msg.data
        self.right_updated = True
        self.calculate_odometry()

    def calculate_odometry(self):

        if not (self.left_updated and self.right_updated):
            return

        self.left_updated = False
        self.right_updated = False

        current_time = self.get_clock().now().nanoseconds

        if self.previous_left is None:
            self.previous_left = self.current_left
            self.previous_right = self.current_right
            self.previous_time = current_time
            self.publish_odometry()
            return

        delta_left = self.current_left - self.previous_left
        delta_right = self.current_right - self.previous_right

        self.previous_left = self.current_left
        self.previous_right = self.current_right

        distance_per_tick = (
            2.0 * math.pi * self.wheel_radius
            / self.ticks_per_revolution
        )

        ds_left = delta_left * distance_per_tick
        ds_right = delta_right * distance_per_tick

        ds = (ds_right + ds_left) / 2.0
        dtheta = (
            ds_right - ds_left
        ) / self.wheel_separation

        dt = (current_time - self.previous_time) / 1e9
        self.previous_time = current_time

        if dt > 0:
            self.linear_velocity = ds / dt
            self.angular_velocity = dtheta / dt
        else:
            self.linear_velocity = 0.0
            self.angular_velocity = 0.0

        self.x += ds * math.cos(
            self.theta + dtheta / 2.0
        )
        self.y += ds * math.sin(
            self.theta + dtheta / 2.0
        )
        self.theta += dtheta

        self.publish_odometry()

    def publish_odometry(self):
        msg = Odometry()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'

        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y

        msg.pose.pose.orientation.z = math.sin(
            self.theta / 2.0
        )
        msg.pose.pose.orientation.w = math.cos(
            self.theta / 2.0
        )

        msg.twist.twist.linear.x = self.linear_velocity
        msg.twist.twist.angular.z = self.angular_velocity

        self.odom_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryCalculator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
