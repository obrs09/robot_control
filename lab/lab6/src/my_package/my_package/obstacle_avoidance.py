"""Create 2 bumper obstacle avoidance for Lab 4.

Publishes only during avoidance or optional laser slow-down. Clear path yields
no velocity command so feedback/teleop can control through the multiplexer.
"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from create_msgs.msg import Bumper


class ObstacleAvoidance(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance')

        self.declare_parameter('bumper_topic', '/bumper')
        self.declare_parameter('use_scan', False)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('slow_speed', 0.08)
        self.declare_parameter('turn_speed', 0.5)
        self.declare_parameter('turn_seconds', 0.9)
        self.declare_parameter('max_turn_seconds', 3.0)
        self.declare_parameter('creep_seconds', 0.45)
        self.declare_parameter('front_threshold', 1.0)
        self.declare_parameter('front_half_angle_deg', 30.0)
        self.declare_parameter('sensor_timeout_sec', 2.0)

        def p(name):
            return self.get_parameter(name).value

        self.slow_speed = float(p('slow_speed'))
        self.turn_speed = abs(float(p('turn_speed')))
        self.turn_seconds = float(p('turn_seconds'))
        self.max_turn_seconds = float(p('max_turn_seconds'))
        self.creep_seconds = float(p('creep_seconds'))
        self.front_threshold = float(p('front_threshold'))
        self.front_half_angle = math.radians(float(p('front_half_angle_deg')))
        self.sensor_timeout = float(p('sensor_timeout_sec'))
        self.use_scan = bool(p('use_scan'))

        self.pub = self.create_publisher(
            Twist, '/obstacle_avoidance/cmd_vel', 10)
        self.ready_pub = self.create_publisher(
            Bool, '/obstacle_avoidance/ready', 10)
        self.bumper_sub = self.create_subscription(
            Bumper, str(p('bumper_topic')), self.bumper_detect, 10)

        self.last_bumper = None
        self.left_pressed = False
        self.right_pressed = False
        self.last_scan = None
        self.laser_front = float('inf')
        if self.use_scan:
            self.scan_sub = self.create_subscription(
                LaserScan, str(p('scan_topic')), self.ob_detect, 10)

        self.phase = 'CLEAR'  # CLEAR, TURN, CREEP
        self.phase_started = time.monotonic()
        self.turn_dir = -1.0
        self.timer = self.create_timer(0.1, self.avoidance_control)
        self.get_logger().info('Bumper avoidance ready; scan enabled=%s' % self.use_scan)

    def bumper_detect(self, msg):
        first = self.last_bumper is None
        self.last_bumper = time.monotonic()
        self.left_pressed = bool(msg.is_left_pressed)
        self.right_pressed = bool(msg.is_right_pressed)
        if first:
            self.get_logger().info('Received first /bumper message')

    def ob_detect(self, msg):
        self.last_scan = time.monotonic()
        closest = float('inf')
        for i, distance in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            if abs(angle) > self.front_half_angle:
                continue
            if not math.isfinite(distance):
                continue
            if msg.range_min <= distance <= msg.range_max:
                closest = min(closest, distance)
        self.laser_front = closest

    def sensors_ready(self, now):
        bumper_ok = (self.last_bumper is not None and
                     now - self.last_bumper < self.sensor_timeout)
        scan_ok = (not self.use_scan or
                   (self.last_scan is not None and
                    now - self.last_scan < self.sensor_timeout))
        return bumper_ok and scan_ok

    def start_turn(self, now):
        self.turn_dir = -1.0 if self.left_pressed else 1.0
        self.phase = 'TURN'
        self.phase_started = now
        side = 'left' if self.left_pressed else 'right'
        self.get_logger().info('Bumper %s hit: turning %s' % (
            side, 'right' if self.turn_dir < 0 else 'left'))

    def avoidance_control(self):
        now = time.monotonic()
        ready = self.sensors_ready(now)
        self.ready_pub.publish(Bool(data=ready))
        if not ready:
            return  # MUX fails closed to zero when the heartbeat is false.

        pressed = self.left_pressed or self.right_pressed
        laser_close = self.use_scan and self.laser_front < self.front_threshold
        cmd = Twist()

        if self.phase == 'CLEAR':
            if pressed:
                self.start_turn(now)
            elif laser_close:
                # Keep the original laser slow-down policy when /scan exists.
                cmd.linear.x = self.slow_speed
                self.pub.publish(cmd)
                return
            else:
                return  # IMPORTANT: do not override lower-priority controllers.

        if self.phase == 'TURN':
            elapsed = now - self.phase_started
            if elapsed >= self.turn_seconds and not pressed and not laser_close:
                self.phase = 'CREEP'
                self.phase_started = now
                self.get_logger().info('Front clear: creeping forward')
            elif elapsed >= self.max_turn_seconds:
                # Forward-only policy: never back away from an obstacle.
                self.pub.publish(Twist())
                return
            else:
                cmd.angular.z = self.turn_dir * self.turn_speed
                self.pub.publish(cmd)
                return

        if self.phase == 'CREEP':
            if pressed:
                self.start_turn(now)
                cmd.angular.z = self.turn_dir * self.turn_speed
                self.pub.publish(cmd)
            elif self.use_scan and laser_close:
                self.phase = 'TURN'
                self.phase_started = now
                cmd.angular.z = self.turn_dir * self.turn_speed
                self.pub.publish(cmd)
            elif now - self.phase_started < self.creep_seconds:
                cmd.linear.x = self.slow_speed
                self.pub.publish(cmd)
            else:
                self.phase = 'CLEAR'
                self.get_logger().info('Avoidance complete; yielding control')

    def stop(self):
        self.pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
