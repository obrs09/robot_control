import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist, PoseStamped

import math
import numpy as np


class DeadReckoning(Node):

    def __init__(self):
        super().__init__('dead_reckoning')

        # Subscriber for odometry
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        # Publisher for robot velocity
        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Publisher for trajectory
        self.path_pub = self.create_publisher(
            Path,
            '/trajectory',
            10
        )

        self.path = Path()
        self.path.header.frame_id = 'odom'

        # Current robot pose
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.odom_received = False

        # Starting pose / transformation
        self.start_saved = False
        self.T_start = None
        self.T_current = None

        # Four goals
        self.goals = [
            (1.0, 0.5, math.pi/2),
            (-1.0, 0.5, math.pi),
            (-1.0, -0.5, -math.pi/2),
            (1.0, -0.5, 0.0)
        ]

        self.goal_index = 0

        # Controller gains
        self.k_rho = 1.0
        self.k_alpha = 1.2
        self.k_beta = -0.5

        # Maximum speeds
        self.max_v = 0.2
        self.max_w = 0.5

        # Goal tolerances
        self.position_tolerance = 0.05
        self.angle_tolerance = 0.05

        # Run controller every 0.1 seconds
        self.timer = self.create_timer(
            0.1,
            self.control
        )

        self.get_logger().info('Dead reckoning node started')


    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.z = msg.pose.pose.position.z

        # Quaternion orientation
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w

        # Convert quaternion to yaw
        siny = 2.0 * (qw * qz + qx * qy)
        cosy = 1.0 - 2.0 * (qy * qy + qz * qz)

        self.theta = math.atan2(siny, cosy)

        # Current robot transformation
        self.T_current = self.make_transform(
            self.x,
            self.y,
            self.z,
            self.theta
        )

        # Save starting pose only once
        if not self.start_saved:

            self.T_start = self.T_current.copy()
            self.start_saved = True

            print()
            print(
                'Starting pose:',
                round(self.x, 2),
                round(self.y, 2),
                round(self.theta, 2)
            )

            # Calculate first absolute goal
            self.set_goal()

        self.odom_received = True

        # Save current pose to trajectory
        pose = PoseStamped()

        pose.header = msg.header
        pose.pose = msg.pose.pose

        self.path.header.stamp = msg.header.stamp
        self.path.poses.append(pose)

        self.path_pub.publish(self.path)


    def normalize_angle(self, angle):

        while angle > math.pi:
            angle -= 2.0 * math.pi

        while angle < -math.pi:
            angle += 2.0 * math.pi

        return angle

    def make_transform(self, x, y, z, theta):

        c = math.cos(theta)
        s = math.sin(theta)

        T = np.array([
            [c, -s, 0.0, x],
            [s,  c, 0.0, y],
            [0.0, 0.0, 1.0, z],
            [0.0, 0.0, 0.0, 1.0]
        ])

        return T

    def set_goal(self):

        dx, dy, dtheta = self.goals[self.goal_index]

        # Translation in odom/world axes
        T_move = self.make_transform(
            dx, dy, 0.0, 0.0
        )

        # Change in orientation
        T_rotate = self.make_transform(
            0.0, 0.0, 0.0, dtheta
        )

        # Desired goal transformation
        self.T_goal = T_move @ self.T_start @ T_rotate
        # Extract goal position and orientation
        self.goal_x = self.T_goal[0, 3]
        self.goal_y = self.T_goal[1, 3]
        self.goal_z = self.T_goal[2, 3]

        self.goal_theta = math.atan2(
            self.T_goal[1, 0],
            self.T_goal[0, 0]
        )

        print()
        print('Goal', self.goal_index + 1)
        print(
            'Absolute goal:',
            round(self.goal_x, 2),
            round(self.goal_y, 2),
            round(self.goal_z, 2),
            round(self.goal_theta, 2)
        )

    def control(self):

        if not self.odom_received:
            return

        # All four goals completed
        if self.goal_index >= len(self.goals):
            return

        # Robot-to-goal transformation
        T_error = np.linalg.inv(self.T_current) @ self.T_goal

        # Position error in robot frame
        dx = T_error[0, 3]
        dy = T_error[1, 3]
        dz = T_error[2, 3]

        # Polar errors
        rho = math.sqrt(dx * dx + dy * dy)

        alpha = self.normalize_angle(
            math.atan2(dy, dx)
        )

        theta_error = math.atan2(
            T_error[1, 0],
            T_error[0, 0]
        )

        beta = self.normalize_angle(
            theta_error - alpha
        )

        cmd = Twist()

        # Goal reached
        if (
            rho < self.position_tolerance
            and abs(theta_error) < self.angle_tolerance
        ):

            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

            self.cmd_pub.publish(cmd)

            print()
            print('Goal', self.goal_index + 1, 'reached')
            print(
                'Final position error:',
                round(rho, 3),
                'm'
            )
            print(
                'Final angle error:',
                round(abs(theta_error), 3),
                'rad'
            )
            print()

            # Move to next goal
            self.goal_index += 1

            # Check if all goals are completed
            if self.goal_index >= len(self.goals):

                self.get_logger().info('All four goals completed')

                return

            # Load next relative goal
            self.set_goal()

            self.get_logger().info(
                'Moving to Goal ' + str(self.goal_index + 1)
            )

            return

        # Turn toward the goal before moving
        if abs(alpha) > 0.6:

            cmd.linear.x = 0.0

            w = self.k_alpha * alpha

            cmd.angular.z = max(
                min(w, self.max_w),
                -self.max_w
            )

            self.cmd_pub.publish(cmd)

            return            

        # If position is reached, only fix orientation
        if rho < self.position_tolerance:

            w = 2.0 * theta_error

            # Minimum rotation speed
            if abs(w) < 0.15:
                w = math.copysign(0.15, theta_error)

            cmd.angular.z = max(
                min(w, self.max_w),
                -self.max_w
            )

        else:

            # Feedback control
            v = self.k_rho * rho

            w = (
                self.k_alpha * alpha
                + self.k_beta * beta
            )

            # Limit velocity
            v = max(min(v, self.max_v), -self.max_v)
            w = max(min(w, self.max_w), -self.max_w)

            cmd.linear.x = v
            cmd.angular.z = w

        self.cmd_pub.publish(cmd)

        print(
            'x:', round(self.x, 2),
            'y:', round(self.y, 2),
            'theta:', round(self.theta, 2),
            'rho:', round(rho, 2),
            'alpha:', round(alpha, 2),
            'beta:', round(beta, 2)
        )


def main(args=None):

    rclpy.init(args=args)

    node = DeadReckoning()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()