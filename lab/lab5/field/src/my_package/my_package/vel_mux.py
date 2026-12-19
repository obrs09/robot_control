"""ROS 2 Lab 4 velocity multiplexer: avoidance > feedback > teleop.

Only this node publishes /cmd_vel. Source messages expire at configured timeouts.
The avoidance node provides a sensor-health heartbeat; missing/unhealthy
heartbeat causes a STOP even if stale feedback or teleop commands exist.
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool


class VelocityMux(Node):
    def __init__(self):
        super().__init__('vel_mux')
        self.declare_parameter('source_topics', [
            '/obstacle_avoidance/cmd_vel',
            '/feedback/cmd_vel',
            '/teleop/cmd_vel',
        ])
        self.declare_parameter('source_priorities', [100, 10, 50])
        self.declare_parameter('source_timeouts_ms', [250, 400, 700])
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('require_avoidance_heartbeat', True)
        self.declare_parameter('heartbeat_timeout_ms', 600)
        self.declare_parameter('max_forward_speed_m_s', 0.2)
        self.declare_parameter('max_turn_speed_rad_s', 0.6)
        self.declare_parameter('allow_reverse', False)

        def p(name):
            return self.get_parameter(name).value

        self.topics = list(p('source_topics'))
        self.priorities = [int(x) for x in p('source_priorities')]
        self.timeouts = [float(t) / 1000.0 for t in p('source_timeouts_ms')]
        if not (len(self.topics) == len(self.priorities) == len(self.timeouts)):
            raise ValueError('source_topics, priorities, timeouts must match')
        if not self.topics or any(t <= 0 for t in self.timeouts):
            raise ValueError('Need nonempty topics and positive timeouts')

        self.require_heartbeat = bool(p('require_avoidance_heartbeat'))
        self.heartbeat_timeout = float(p('heartbeat_timeout_ms')) / 1000.0
        self.max_forward = abs(float(p('max_forward_speed_m_s')))
        self.max_turn = abs(float(p('max_turn_speed_rad_s')))
        self.allow_reverse = bool(p('allow_reverse'))
        publish_hz = max(1.0, float(p('publish_rate_hz')))

        self.commands = [None] * len(self.topics)
        self.last_seen = [None] * len(self.topics)
        self.last_heartbeat = None
        self.avoidance_ready = False
        self.last_selected = None

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subs = [self.create_subscription(
            Twist, topic, lambda msg, i=i: self.on_twist(i, msg), 10)
            for i, topic in enumerate(self.topics)]
        self.heartbeat_sub = self.create_subscription(
            Bool, '/obstacle_avoidance/ready', self.on_heartbeat, 10)
        self.timer = self.create_timer(1.0 / publish_hz, self.tick)
        self.get_logger().info('MUX priority: ' + ', '.join(
            '%s=%d' % (topic, priority)
            for topic, priority in zip(self.topics, self.priorities)))

    def on_twist(self, idx, msg):
        self.commands[idx] = msg
        self.last_seen[idx] = time.monotonic()

    def on_heartbeat(self, msg):
        self.last_heartbeat = time.monotonic()
        self.avoidance_ready = bool(msg.data)

    @staticmethod
    def clamp(value, lower, upper):
        return max(lower, min(value, upper))

    def tick(self):
        now = time.monotonic()
        healthy = (not self.require_heartbeat or
                   (self.last_heartbeat is not None and
                    now - self.last_heartbeat < self.heartbeat_timeout and
                    self.avoidance_ready))

        valid = []
        if healthy:
            valid = [i for i in range(len(self.topics))
                     if self.last_seen[i] is not None and
                     now - self.last_seen[i] < self.timeouts[i]]

        cmd = Twist()
        if valid:
            chosen = max(valid, key=lambda i: (self.priorities[i], -i))
            source = self.commands[chosen]
            min_linear = -self.max_forward if self.allow_reverse else 0.0
            cmd.linear.x = self.clamp(
                source.linear.x, min_linear, self.max_forward)
            cmd.angular.z = self.clamp(
                source.angular.z, -self.max_turn, self.max_turn)
            selected = self.topics[chosen]
        elif not healthy:
            selected = 'STOP (avoidance sensors/heartbeat unhealthy)'
        else:
            selected = 'STOP (no fresh command)'

        self.pub.publish(cmd)
        if selected != self.last_selected:
            self.last_selected = selected
            self.get_logger().info('Selected: ' + selected)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = VelocityMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
