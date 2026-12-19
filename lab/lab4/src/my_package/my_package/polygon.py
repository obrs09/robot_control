#!/usr/bin/env python3

import math
import rclpy

from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class Polygon(Node):

    def __init__(self):
        super().__init__('polygon')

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

        # Check position and angle every 0.05 seconds
        self.timer = self.create_timer(
            0.05,
            self.move_robot
        )

        # Square settings
        self.sides = 4
        self.side_length = 0.75

        # Normal speeds
        self.linear_speed = 0.1
        self.angular_speed = 0.1

        # Slow speeds near target
        self.slow_linear_speed = 0.05
        self.slow_angular_speed = 0.1

        # Exterior turn angle for square = 90 degrees
        self.turn_angle = ( 2*math.pi) / self.sides

        # Current odometry
        self.x = None
        self.y = None
        self.yaw = None

        # Starting position for current side
        self.start_x = None
        self.start_y = None

        # Starting angle for current turn
        self.turn_start_yaw = None

        # Side counter
        self.current_side = 0

        # States:
        # forward
        # turn
        # done
        self.state = 'forward'


    def odom_callback(self, msg):

        # Current position
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        # Current orientation quaternion
        q = msg.pose.pose.orientation

        # Convert quaternion to yaw
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

        self.yaw = math.atan2(siny, cosy)

        # Save initial starting position
        if self.start_x is None:
            self.start_x = self.x
            self.start_y = self.y


    def move_robot(self):

        # Wait until odometry is received
        if self.x is None or self.yaw is None:
            return

        msg = Twist()

        # -----------------------------------
        # MOVE FORWARD
        # -----------------------------------

        if self.state == 'forward':

            distance = math.sqrt(
                (self.x - self.start_x) ** 2 +
                (self.y - self.start_y) ** 2
            )

            remaining = self.side_length - distance

            # Continue moving
            if remaining > 0.01:

                # Slow down near the endpoint
                if remaining < 0.15:
                    msg.linear.x = self.slow_linear_speed
                else:
                    msg.linear.x = self.linear_speed

                msg.angular.z = 0.0

            # Side completed
            else:

                msg.linear.x = 0.0
                msg.angular.z = 0.0

                self.get_logger().info(
                    f'Side {self.current_side + 1} completed. '
                    f'Distance = {distance:.3f} m'
                )

                # Save yaw before turning
                self.turn_start_yaw = self.yaw

                self.state = 'turn'


        # -----------------------------------
        # TURN
        # -----------------------------------

        elif self.state == 'turn':

            angle_turned = self.yaw - self.turn_start_yaw

            # Handle wrap from +pi to -pi
            if angle_turned < 0:
                angle_turned += 2 * math.pi

            remaining_angle = self.turn_angle - angle_turned

            # Continue turning
            if remaining_angle > 0.01:

                msg.linear.x = 0.0

                # Slow down near the target angle
                if remaining_angle < 0.15:
                    msg.angular.z = self.slow_angular_speed
                else:
                    msg.angular.z = self.angular_speed

            # Turn completed
            else:

                msg.linear.x = 0.0
                msg.angular.z = 0.0

                self.current_side += 1

                self.get_logger().info(
                    f'Turn {self.current_side} completed. '
                    f'Angle = {math.degrees(angle_turned):.2f} degrees'
                )

                # Check if square is finished
                if self.current_side >= self.sides:

                    self.state = 'done'

                    self.get_logger().info(
                        'Square completed'
                    )

                else:

                    # New starting point for next side
                    self.start_x = self.x
                    self.start_y = self.y

                    self.state = 'forward'


        # -----------------------------------
        # STOP
        # -----------------------------------

        elif self.state == 'done':

            msg.linear.x = 0.0
            msg.angular.z = 0.0


        self.publisher_.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = Polygon()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()