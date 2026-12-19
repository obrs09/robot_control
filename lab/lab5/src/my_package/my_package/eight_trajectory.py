import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, Point
from visualization_msgs.msg import Marker, MarkerArray

import math
import numpy as np
import threading
import time


class EightTrajectory(Node):

    def __init__(self):
        super().__init__('eight_trajectory')

        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/trajectories', 10
        )

        # Current pose from odometry
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.theta = 0.0
        self.odom_received = False
        self.last_odom_time = None
        self.odom_count = 0
        self.odom_warning_shown = False

        # Homogeneous transformations
        self.T_current = None
        self.T_start = None
        self.T_goal = None
        self.start_theta = 0.0

        # Goal positions measured in odom-aligned directions.
        # Final heading offsets are relative to each trial's start yaw.
        self.goals = [
            (0.0,  1.25, 0.0),
            (1.0,  1.0, 0.0),
            (1.25,  0.0, 0.0),
            (1.0, -1.0, 0.0),
            (0.0, -1.25, math.pi),
            (-1.0, -1.0, math.pi),
            (-1.25,  0.0, math.pi),
            (-1.0,  1.0, math.pi)
        ]
        self.goal_index = 0

        # Polar controller gains
        self.k_rho = 1.0
        self.k_alpha = 1.2
        self.k_beta = -0.5
        self.max_v = 0.1
        self.max_w = 0.3
        self.position_tolerance = 0.05
        self.angle_tolerance = 0.05

        # Before each trial, turn 90 degrees relative to the start yaw.
        self.min_turn_speed = 0.12
        self.odom_timeout = 0.5

        # Optional safety behavior for targets substantially behind the robot.
        # Enable for hardware only after checking the changed path in Gazebo.
        self.turn_first_if_behind = False

        # Trial state
        self.experiment_started = False
        self.running_trial = False
        self.aligning = False
        self.waiting_for_enter = False
        self.next_trial_requested = False
        self.request_odom_count = 0

        # Relative x/y points for all eight overlaid trajectories
        self.trajectories = [[] for _ in range(8)]

        self.timer = self.create_timer(0.1, self.control)
        self.marker_timer = self.create_timer(
            0.2, self.publish_trajectories
        )

        self.get_logger().info('Eight trajectory experiment started')

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.z = msg.pose.pose.position.z

        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w

        siny = 2.0 * (qw * qz + qx * qy)
        cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
        self.theta = math.atan2(siny, cosy)

        self.T_current = self.make_transform(
            self.x, self.y, self.z, self.theta
        )
        self.last_odom_time = time.monotonic()
        self.odom_received = True
        self.odom_count += 1
        self.odom_warning_shown = False

        # First trajectory begins when the first odometry arrives
        if not self.experiment_started:
            self.experiment_started = True
            self.start_trial()

        # Do not include the initial in-place alignment in the path
        if self.running_trial and not self.aligning:
            T_shift = self.make_transform(
                -self.T_start[0, 3],
                -self.T_start[1, 3],
                -self.T_start[2, 3],
                0.0
            )
            T_relative = T_shift @ self.T_current
            self.trajectories[self.goal_index].append(
                (T_relative[0, 3], T_relative[1, 3])
            )

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def make_transform(self, x, y, z, theta):
        c = math.cos(theta)
        s = math.sin(theta)
        return np.array([
            [c, -s, 0.0, x],
            [s,  c, 0.0, y],
            [0.0, 0.0, 1.0, z],
            [0.0, 0.0, 0.0, 1.0]
        ])

    def start_trial(self):
        # Store the latest starting pose once for this trial
        self.T_start = self.T_current.copy()
        self.start_theta = self.theta
        self.set_goal()

        self.aligning = True
        self.running_trial = True
        self.waiting_for_enter = False
        self.next_trial_requested = False

        print('\n--------------------------------')
        print('Starting trajectory', self.goal_index + 1)
        print('Starting pose:',
              round(self.x, 3), round(self.y, 3),
              round(self.z, 3), round(self.theta, 3))
        print('--------------------------------')

    def set_goal(self):
        dx, dy, dtheta = self.goals[self.goal_index]

        # World/odom-axis translation: same convention as the 4-goal code
        T_move = self.make_transform(dx, dy, 0.0, 0.0)

        # Goal yaw relative to the orientation at the start of this trial
        T_rotate = self.make_transform(0.0, 0.0, 0.0, dtheta)
        self.T_goal = T_move @ self.T_start @ T_rotate

        goal_x = self.T_goal[0, 3]
        goal_y = self.T_goal[1, 3]
        goal_z = self.T_goal[2, 3]
        goal_theta = math.atan2(
            self.T_goal[1, 0], self.T_goal[0, 0]
        )
        print('\nTrajectory', self.goal_index + 1)
        print('Relative goal:', self.goals[self.goal_index])
        print('Absolute goal:',
              round(goal_x, 3), round(goal_y, 3),
              round(goal_z, 3), round(goal_theta, 3))

    def control(self):
        if not self.odom_received:
            return

        # No movement if odometry stops arriving
        if time.monotonic() - self.last_odom_time > self.odom_timeout:
            self.stop_robot()
            if not self.odom_warning_shown:
                self.get_logger().warn('Odometry is stale. Robot stopped.')
                self.odom_warning_shown = True
            return

        # Start the next trial only after an odometry update following ENTER
        if self.next_trial_requested:
            if self.odom_count > self.request_odom_count:
                self.start_trial()
            return

        if not self.running_trial:
            return

        cmd = Twist()

        # First align +90 degrees relative to the start heading
        # Initial alignment
        if self.aligning:

            if self.goal_index < 4:
                initial_turn = math.pi / 2
            else:
                initial_turn = -math.pi / 2

            desired_heading = self.start_theta + initial_turn
            heading_error = self.normalize_angle(
                desired_heading - self.theta
            )

            if abs(heading_error) < self.angle_tolerance:
                self.aligning = False
                self.cmd_pub.publish(cmd)
                print('Initial heading aligned. Moving to goal.')
                return

            w = 1.2 * heading_error
            if abs(w) < self.min_turn_speed:
                w = math.copysign(self.min_turn_speed, heading_error)
            cmd.angular.z = max(min(w, self.max_w), -self.max_w)
            self.cmd_pub.publish(cmd)
            return

        # Relative pose error using 4x4 HTMs
        T_error = np.linalg.inv(self.T_current) @ self.T_goal
        dx = T_error[0, 3]
        dy = T_error[1, 3]
        rho = math.sqrt(dx * dx + dy * dy)
        alpha = self.normalize_angle(math.atan2(dy, dx))
        theta_error = math.atan2(T_error[1, 0], T_error[0, 0])
        beta = self.normalize_angle(theta_error - alpha)

        if (rho < self.position_tolerance and
                abs(theta_error) < self.angle_tolerance):
            self.cmd_pub.publish(cmd)
            self.running_trial = False

            print('\nTrajectory', self.goal_index + 1, 'completed')
            print('Reached pose:',
                  round(self.x, 3), round(self.y, 3),
                  round(self.z, 3), round(self.theta, 3))
            print('Final position error:', round(rho, 3), 'm')
            print('Final angle error:', round(abs(theta_error), 3), 'rad')

            self.goal_index += 1
            if self.goal_index >= len(self.goals):
                self.get_logger().info('All 8 trajectories completed')
                return

            self.ask_for_enter()
            return

        # Close to the target: correct final heading only
        if rho < self.position_tolerance:
            w = 2.0 * theta_error
            if abs(w) < self.min_turn_speed:
                w = math.copysign(self.min_turn_speed, theta_error)
            cmd.angular.z = max(min(w, self.max_w), -self.max_w)

        # Optional: face distant goals behind the robot before driving
        elif self.turn_first_if_behind and abs(alpha) > math.pi / 2:
            cmd.angular.z = max(
                min(self.k_alpha * alpha, self.max_w), -self.max_w
            )

        else:
            v = self.k_rho * rho
            w = self.k_alpha * alpha + self.k_beta * beta
            cmd.linear.x = max(min(v, self.max_v), -self.max_v)
            cmd.angular.z = max(min(w, self.max_w), -self.max_w)

        self.cmd_pub.publish(cmd)
        print('Trajectory:', self.goal_index + 1,
              'x:', round(self.x, 2),
              'y:', round(self.y, 2),
              'theta:', round(self.theta, 2),
              'rho:', round(rho, 2),
              'alpha:', round(alpha, 2),
              'beta:', round(beta, 2))

    def ask_for_enter(self):
        if self.waiting_for_enter:
            return
        self.waiting_for_enter = True
        thread = threading.Thread(target=self.wait_for_enter, daemon=True)
        thread.start()

    def wait_for_enter(self):
        print('\nMove the robot back to the starting position.')
        try:
            input('Then press ENTER to start the next trajectory...')
            self.request_odom_count = self.odom_count
            self.next_trial_requested = True
        except EOFError:
            self.get_logger().warn('No terminal input. Trial is paused.')

    def publish_trajectories(self):
        marker_array = MarkerArray()
        for i, path in enumerate(self.trajectories):
            if not path:
                continue
            marker = Marker()
            marker.header.frame_id = 'odom'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'eight_trajectories'
            marker.id = i
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.04
            marker.color.r = 1.0
            marker.color.g = 0.2
            marker.color.b = 0.2
            marker.color.a = 1.0
            marker.pose.orientation.w = 1.0

            for x, y in path:
                point = Point()
                point.x = float(x)
                point.y = float(y)
                point.z = 0.02
                marker.points.append(point)
            marker_array.markers.append(marker)
        self.marker_pub.publish(marker_array)

    def stop_robot(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = EightTrajectory()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()