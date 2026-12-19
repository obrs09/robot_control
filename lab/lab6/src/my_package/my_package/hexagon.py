#!/usr/bin/env python3

import math
import rclpy

from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class Hexagon(Node):

    def __init__(self):
        super().__init__('hexagon')

        self.publisher_ = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.timer = self.create_timer(
            0.1,
            self.move_robot
        )

        # Hexagon settings
        self.sides = 6
        self.side_length = 1.0

        self.linear_speed = 0.2
        self.angular_speed = 0.4

        # 60 degree turn
        self.turn_angle = (2 * math.pi) / self.sides

        self.x = None
        self.y = None
        self.yaw = None

        self.start_x = None
        self.start_y = None

        self.previous_yaw = None
        self.angle_turned = 0.0

        self.current_side = 0

        self.state = 'forward'

    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

        new_yaw = math.atan2(siny, cosy)

        if self.previous_yaw is not None and self.state == 'turn':

            difference = new_yaw - self.previous_yaw

            if difference > math.pi:
                difference -= 2 * math.pi

            elif difference < -math.pi:
                difference += 2 * math.pi

            self.angle_turned += abs(difference)

        self.previous_yaw = new_yaw
        self.yaw = new_yaw

        if self.start_x is None:
            self.start_x = self.x
            self.start_y = self.y

    def move_robot(self):

        if self.x is None:
            return

        msg = Twist()

        # Move straight
        if self.state == 'forward':

            distance = math.sqrt(
                (self.x - self.start_x) ** 2 +
                (self.y - self.start_y) ** 2
            )

            if distance < self.side_length:

                msg.linear.x = self.linear_speed

            else:

                msg.linear.x = 0.0

                self.state = 'turn'
                self.angle_turned = 0.0

                self.get_logger().info(
                    f'Side {self.current_side + 1} completed'
                )

        # Turn 60 degrees
        elif self.state == 'turn':

            if self.angle_turned < self.turn_angle:

                msg.angular.z = self.angular_speed

            else:

                msg.angular.z = 0.0

                self.current_side += 1

                if self.current_side >= self.sides:

                    self.state = 'done'

                    self.get_logger().info(
                        'Hexagon completed'
                    )

                else:

                    self.start_x = self.x
                    self.start_y = self.y

                    self.state = 'forward'

        # Stop
        elif self.state == 'done':

            msg.linear.x = 0.0
            msg.angular.z = 0.0

        self.publisher_.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = Hexagon()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()