"""Create 2 six-sector bumper-light (IR) obstacle avoidance for Lab 4.

The six light flags/signals and the two touch flags all live in create_msgs/Bumper.
Light triggers obstacle avoidance before contact; contact backup is optional.
Only publishes Twist while actively avoiding, to permit Lab 3/teleop otherwise.
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String
from create_msgs.msg import Bumper


LIGHT_FLAG_FIELDS = (
    'is_light_left', 'is_light_front_left', 'is_light_center_left',
    'is_light_center_right', 'is_light_front_right', 'is_light_right'
)
LIGHT_SIGNAL_FIELDS = (
    'light_signal_left', 'light_signal_front_left', 'light_signal_center_left',
    'light_signal_center_right', 'light_signal_front_right', 'light_signal_right'
)


class ObstacleAvoidanceLight(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance')
        self.declare_parameter('bumper_topic', '/bumper')
        self.stop_only = self.declare_parameter('stop_only', False).value
        if self.stop_only:
            self.state_pub = self.create_publisher(String, '/obstacle_avoidance/straight_state', 10)
            self.pivot_request = None
            self.pivot_sub = self.create_subscription(Twist,'/lab7/ir_pivot',self.on_pivot,1)
        self.declare_parameter('turn_speed', 0.5)
        self.declare_parameter('slow_speed', 0.08)
        self.declare_parameter('turn_seconds', 0.8)
        self.declare_parameter('max_turn_seconds', 3.0)
        self.declare_parameter('creep_seconds', 0.35)
        self.declare_parameter('sensor_timeout_sec', 2.0)
        self.declare_parameter('use_light_flags', True)
        self.declare_parameter('use_raw_threshold', False)
        self.declare_parameter('light_on_threshold', 250)
        self.declare_parameter('light_off_threshold', 160)
        self.declare_parameter('trigger_samples', 2)
        self.declare_parameter('release_samples', 3)
        self.declare_parameter('use_bumper_backup', True)

        def p(name):
            return self.get_parameter(name).value

        self.turn_speed = abs(float(p('turn_speed')))
        self.slow_speed = float(p('slow_speed'))
        self.turn_seconds = float(p('turn_seconds'))
        self.max_turn_seconds = float(p('max_turn_seconds'))
        self.creep_seconds = float(p('creep_seconds'))
        self.sensor_timeout = float(p('sensor_timeout_sec'))
        self.use_flags = bool(p('use_light_flags'))
        self.use_raw = bool(p('use_raw_threshold'))
        self.on_threshold = int(p('light_on_threshold'))
        self.off_threshold = int(p('light_off_threshold'))
        self.trigger_samples = max(1, int(p('trigger_samples')))
        self.release_samples = max(1, int(p('release_samples')))
        self.use_bumper_backup = bool(p('use_bumper_backup'))

        if self.use_raw and self.off_threshold >= self.on_threshold:
            raise ValueError('light_off_threshold must be below light_on_threshold')
        if not self.use_flags and not self.use_raw:
            raise ValueError('Enable use_light_flags or use_raw_threshold')

        self.pub = self.create_publisher(
            Twist, '/obstacle_avoidance/cmd_vel', 10)
        self.ready_pub = self.create_publisher(
            Bool, '/obstacle_avoidance/ready', 10)
        self.sub = self.create_subscription(
            Bumper, str(p('bumper_topic')), self.bumper_detect, 10)

        self.last_bumper = None
        self.raw_latched = [False] * 6
        self.light_hits = [False] * 6
        self.left_pressed = False
        self.right_pressed = False
        self.hit_count = 0
        self.clear_count = 0
        self.hazard = False
        self.phase = 'CLEAR'
        self.phase_started = time.monotonic()
        self.turn_dir = -1.0
        self.timer = self.create_timer(0.1, self.avoidance_control)
        self.get_logger().info('Light-sensor avoidance active: /bumper has 6 IR sectors')

    def bumper_detect(self, msg):
        first = self.last_bumper is None
        self.last_bumper = time.monotonic()
        self.left_pressed = bool(msg.is_left_pressed)
        self.right_pressed = bool(msg.is_right_pressed)
        if self.stop_only and (self.left_pressed or self.right_pressed) and self.phase != 'CONTACT':
            # Capture a short physical press even between timer ticks.
            self.phase = 'CONTACT'
            self.pub.publish(Twist())
            self.state_pub.publish(String(data=self.phase))

        flags = [bool(getattr(msg, field)) for field in LIGHT_FLAG_FIELDS]
        raw = [int(getattr(msg, field)) for field in LIGHT_SIGNAL_FIELDS]
        for i, reading in enumerate(raw):
            if self.use_raw:
                if reading >= self.on_threshold:
                    self.raw_latched[i] = True
                elif reading <= self.off_threshold:
                    self.raw_latched[i] = False
            self.light_hits[i] = ((self.use_flags and flags[i]) or
                                  (self.use_raw and self.raw_latched[i]))

        touch = self.use_bumper_backup and (
            self.left_pressed or self.right_pressed)
        detected = any(self.light_hits) or touch
        if detected:
            self.hit_count += 1
            self.clear_count = 0
            if self.hit_count >= self.trigger_samples:
                self.hazard = True
        else:
            self.clear_count += 1
            self.hit_count = 0
            if self.clear_count >= self.release_samples:
                self.hazard = False

        if first:
            self.get_logger().info('Received first /bumper IR readings')

    def on_pivot(self,msg):
        self.pivot_request=None
        if (self.phase=='IR' and msg.linear.x==0. and 0.<abs(msg.angular.z)<=.25):
            self.pivot_request=(time.monotonic(),float(msg.angular.z))

    def choose_turn_direction(self):
        # Turn away from the more strongly triggered half of the IR array.
        left = sum(self.light_hits[:3])
        right = sum(self.light_hits[3:])
        if self.use_bumper_backup:
            left += 2 * int(self.left_pressed)
            right += 2 * int(self.right_pressed)
        return -1.0 if left >= right else 1.0

    def avoidance_control(self):
        now = time.monotonic()
        ready = (self.last_bumper is not None and
                 now - self.last_bumper < self.sensor_timeout)
        self.ready_pub.publish(Bool(data=ready))
        if not ready:
            return

        cmd = Twist()
        if self.stop_only:
            if self.phase != 'CONTACT':
                # Preserve the last classification through release debounce. A
                # lone outer light is a wall to follow, not a blocked lane.
                left,fl,cl,cr,fr,right=self.light_hits
                if not self.hazard:
                    self.phase='CLEAR'
                elif cl or cr or ((left or fl) and (right or fr)):
                    self.phase='IR'
                elif fl or fr:
                    self.phase='EDGE_LEFT' if fl else 'EDGE_RIGHT'
                elif left or right:
                    self.phase='SIDE_LEFT' if left else 'SIDE_RIGHT'
                elif self.phase=='CLEAR':
                    self.phase='IR'
            # The priority channel never passes translation during front IR.
            # Only a fresh, map-checked request pointing away may pivot.
            req=getattr(self,'pivot_request',None)
            if self.phase!='IR':
                self.pivot_request=None
            elif (req and 0<=now-req[0]<.15 and now-self.last_bumper<.25
                  and not self.left_pressed and not self.right_pressed):
                w=req[1]
                if ((cl or cr) and ((w<0 and not (fr or right) and cl)
                                    or (w>0 and not (fl or left) and cr))):
                    cmd.angular.z=w
            if self.phase in ('IR','CONTACT'):
                self.pub.publish(cmd)
            self.state_pub.publish(String(data=self.phase))
            return
        if self.phase == 'CLEAR':
            if not self.hazard:
                return  # No active avoidance command: yield to feedback/teleop.
            self.turn_dir = self.choose_turn_direction()
            self.phase = 'TURN'
            self.phase_started = now
            self.get_logger().info('IR obstacle (L=%s R=%s); turning %s' % (
                self.light_hits[:3], self.light_hits[3:],
                'right' if self.turn_dir < 0 else 'left'))

        if self.phase == 'TURN':
            elapsed = now - self.phase_started
            if elapsed >= self.turn_seconds and not self.hazard:
                self.phase = 'CREEP'
                self.phase_started = now
                self.get_logger().info('IR clear: creeping forward')
            elif elapsed >= self.max_turn_seconds:
                self.pub.publish(Twist())  # Never reverse or creep into active IR.
                return
            else:
                cmd.angular.z = self.turn_dir * self.turn_speed
                self.pub.publish(cmd)
                return

        if self.phase == 'CREEP':
            if self.hazard:
                self.turn_dir = self.choose_turn_direction()
                self.phase = 'TURN'
                self.phase_started = now
                cmd.angular.z = self.turn_dir * self.turn_speed
                self.pub.publish(cmd)
            elif now - self.phase_started < self.creep_seconds:
                cmd.linear.x = self.slow_speed
                self.pub.publish(cmd)
            else:
                self.phase = 'CLEAR'
                self.get_logger().info('Light avoidance complete; yielding control')

    def stop(self):
        self.pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ObstacleAvoidanceLight()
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
