"""Short Tag 1 visual-feedback trials in the fixed Part 2 test frame."""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String

from my_package.lab5_math import normalize_angle, yaw_from_quaternion


class SingleGoal(Node):
    def __init__(self):
        super().__init__('lab5_single_goal')
        self.gx = self.declare_parameter('target_x', 0.20).value
        self.gy = self.declare_parameter('target_y', 0.0).value
        self.yaw = math.radians(self.declare_parameter('target_yaw_deg', 0.0).value)
        self.timeout = self.declare_parameter('trial_timeout_s', 90.0).value
        if not all(math.isfinite(v) for v in (self.gx, self.gy, self.yaw, self.timeout)) or self.timeout <= 0:
            raise ValueError('Goal must be finite and timeout must be positive')
        self.started = time.monotonic()
        self.pose = None
        self.pose_stamp = self.odom_stamp = 0
        self.stationary = False
        self.ready_at = self.obstacle_at = -math.inf
        self.first_stable_stamp = None
        self.terminal = None
        self.last_phase = None
        self.cmd = self.create_publisher(Twist, '/lab5/part22/cmd_vel', 10)
        self.state = self.create_publisher(String, '/lab5/part22/state', 10)
        self.create_subscription(PoseStamped, '/lab5/part22/pose', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, '/obstacle_avoidance/ready', self.on_ready, 10)
        self.create_subscription(Twist, '/obstacle_avoidance/cmd_vel', self.on_obstacle, 10)
        self.create_timer(0.05, self.tick)

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def on_pose(self, msg):
        stamp = self.stamp(msg)
        if msg.header.frame_id != 'test_start' or stamp <= self.pose_stamp:
            return
        p, q = msg.pose.position, msg.pose.orientation
        yaw = yaw_from_quaternion((q.x, q.y, q.z, q.w))
        if all(math.isfinite(v) for v in (p.x, p.y, yaw)):
            self.pose, self.pose_stamp = (p.x, p.y, yaw), stamp

    def on_odom(self, msg):
        stamp = self.stamp(msg)
        if stamp <= self.odom_stamp:
            return
        self.odom_stamp = stamp
        v = msg.twist.twist
        self.stationary = math.hypot(v.linear.x, v.linear.y) < 0.01 and abs(v.angular.z) < 0.04

    def on_ready(self, msg):
        self.ready_at = time.monotonic() if msg.data else -math.inf

    def on_obstacle(self, _msg):
        # The existing avoidance node emits commands only during a hazard response.
        self.obstacle_at = time.monotonic()

    def feedback(self):
        x, y, yaw = self.pose
        dx, dy = self.gx - x, self.gy - y
        distance = math.hypot(dx, dy)
        limit_turn = lambda w: max(-0.35, min(0.35, w))
        if distance > 0.025:
            bearing = normalize_angle(math.atan2(dy, dx) - yaw)
            speed = min(0.08, 0.85 * distance) * max(0.0, math.cos(bearing))
            return 'DRIVE', speed if abs(bearing) < 0.55 else 0.0, limit_turn(1.6 * bearing)
        error = normalize_angle(self.yaw - yaw)
        if abs(error) > math.radians(3):
            return 'TURN', 0.0, limit_turn(1.5 * error)
        return 'SETTLE', 0.0, 0.0

    def tick(self):
        now = time.monotonic()
        ns = self.get_clock().now().nanoseconds
        def fresh(stamp, limit):
            return stamp > 0 and -0.05 <= (ns - stamp) * 1e-9 <= limit

        v = w = 0.0
        if self.terminal:
            phase = self.terminal
        elif now - self.started >= self.timeout:
            self.terminal = phase = 'TIMEOUT'
        elif now - self.ready_at >= 0.5:
            phase = 'WAIT_BUMPER'
        elif now - self.obstacle_at < 0.35:
            phase = 'WAIT_OBSTACLE'
        elif not fresh(self.odom_stamp, 0.45):
            phase = 'WAIT_ODOM'
        elif not fresh(self.pose_stamp, 0.35):
            phase = 'WAIT_TAG1'
        else:
            phase, v, w = self.feedback()
        if phase == 'SETTLE' and self.stationary:
            if self.first_stable_stamp is None:
                self.first_stable_stamp = self.pose_stamp
            if self.pose_stamp - self.first_stable_stamp >= 500_000_000:
                self.terminal = phase = 'COMPLETE'
        else:
            self.first_stable_stamp = None
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        self.cmd.publish(cmd)
        self.state.publish(String(data=phase))
        if phase != self.last_phase:
            self.get_logger().info('Part 2.2: ' + phase)
            self.last_phase = phase


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = SingleGoal()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.cmd.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
