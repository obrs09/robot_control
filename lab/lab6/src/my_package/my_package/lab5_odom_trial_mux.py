"""Fail-closed velocity multiplexer for supervised odometry maze trials.

Only this node publishes /cmd_vel. The original Lab 5 vision-safe mux remains
unchanged, with its calibration verification requirements intact.
"""
import time

import rclpy
from create_msgs.msg import Bumper
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Empty
from std_srvs.srv import Trigger

from my_package.vel_mux import VelocityMux


class OdomTrialMux(VelocityMux):
    def __init__(self):
        super().__init__()
        self.declare_parameter('enable_motion', False)
        self.declare_parameter('bumper_timeout_s', 0.75)
        self.enabled = bool(self.get_parameter('enable_motion').value)
        self.bumper_timeout = float(self.get_parameter('bumper_timeout_s').value)
        self.stopped_forever = False
        self.route_active = False
        self.route_rx = None
        self.bumper_rx = None
        self.route_sub = self.create_subscription(Bool, '/lab5/route_active', self.on_route, 10)
        self.bumper_sub = self.create_subscription(Bumper, '/bumper', self.on_bumper, 10)
        self.drop_sub = self.create_subscription(Empty, '/wheeldrop', self.on_wheeldrop, 10)
        self.stop_service = self.create_service(Trigger, '/lab5_trial/stop', self.on_stop)
        self.get_logger().warn('ODOMETRY TRIAL MUX %s. '
                               'Stop service: /lab5_trial/stop' %
                               ('ARMED' if self.enabled else 'DISARMED'))

    def on_route(self, msg):
        self.route_active = bool(msg.data)
        self.route_rx = time.monotonic()

    def on_bumper(self, msg):
        self.bumper_rx = time.monotonic()
        if msg.is_left_pressed or msg.is_right_pressed:
            if not self.stopped_forever:
                self.get_logger().error('CONTACT: latching emergency stop')
            self.stopped_forever = True
            self.pub.publish(Twist())

    def on_wheeldrop(self, msg):
        self.stopped_forever = True
        self.get_logger().error('WHEEL DROP: latching emergency stop')
        self.pub.publish(Twist())

    def on_stop(self, request, response):
        self.stopped_forever = True
        self.pub.publish(Twist())
        response.success = True
        response.message = 'Trial stopped and latched. Restart launch to rearm.'
        return response

    def tick(self):
        now = time.monotonic()
        route_fresh = (self.route_active and self.route_rx is not None and
                       now - self.route_rx < 0.4)
        bumper_fresh = (self.bumper_rx is not None and
                        now - self.bumper_rx < self.bumper_timeout)
        if (not self.enabled or self.stopped_forever or
                not route_fresh or not bumper_fresh):
            self.pub.publish(Twist())
            return
        # Parent additionally checks obstacle avoidance heartbeat/freshness,
        # source priorities, source timeouts, and output speed limits.
        super().tick()


def main(args=None):
    rclpy.init(args=args)
    node = OdomTrialMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            node.pub.publish(Twist())
            time.sleep(0.03)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
