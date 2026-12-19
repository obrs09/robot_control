"""Supervised, bounded IR avoidance for the Lab 5 odometry-only Goal B trial.

Publishes only /obstacle_avoidance/cmd_vel (never /cmd_vel) and sensor-health
heartbeat. Robot odometry is NOT reset. The goal controller always targets B.

If light hazards persist, recovery times out into a latched stop, not an
indefinite high-priority zero-velocity publisher that silently runs forever.

A right turn away from left-side-only IR can be yielded to the navigation
controller ONLY with explicit operator opt-in and verified turning clearance.
Physical bumper contact and non-left-side IR still block that turn.
"""
import time

import rclpy
from create_msgs.msg import Bumper
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String


LIGHT_FIELDS = (
    'is_light_left', 'is_light_front_left', 'is_light_center_left',
    'is_light_center_right', 'is_light_front_right', 'is_light_right',
)


def light_hazard(flags):
    """Left-hand, central, right-hand classifications from six IR flags."""
    return any(flags[:2]), any(flags[2:4]), any(flags[4:])


def can_yield_right_turn(flags, contact, desired, phase, active, permit):
    """Conservative, explicit operator-approved away-turn exception.

    Only for in-place right turn at B when hazard is confined to left/left-front,
    NEVER if physical contact, central/front, or right-side IR is reported.
    """
    left, front, right = light_hazard(flags)
    return (permit and active and phase.startswith('B TURN') and
            not contact and left and not front and not right and
            desired is not None and abs(desired.linear.x) < 0.01 and
            desired.angular.z < -0.04)


class GoalBAvoidance(Node):
    def __init__(self):
        super().__init__('lab5_goal_b_avoidance')
        self.declare_parameter('bumper_topic', '/bumper')
        self.declare_parameter('sensor_timeout_s', 0.75)
        self.declare_parameter('command_timeout_s', 0.45)
        self.declare_parameter('turn_speed_rad_s', 0.20)
        self.declare_parameter('creep_speed_m_s', 0.035)
        self.declare_parameter('creep_turn_rad_s', 0.10)
        self.declare_parameter('turn_seconds', 0.60)
        self.declare_parameter('creep_seconds', 0.30)
        self.declare_parameter('max_avoidance_s', 4.0)
        self.declare_parameter('max_away_turn_s', 12.0)
        self.declare_parameter('trigger_samples', 2)
        self.declare_parameter('release_samples', 3)
        self.declare_parameter('allow_verified_right_turn_away_from_left_ir', False)
        p = lambda key: self.get_parameter(key).value
        self.sensor_timeout = float(p('sensor_timeout_s'))
        self.command_timeout = float(p('command_timeout_s'))
        self.turn_speed = min(abs(float(p('turn_speed_rad_s'))), 0.25)
        self.creep_speed = min(max(float(p('creep_speed_m_s')), 0.0), 0.05)
        self.creep_turn = min(abs(float(p('creep_turn_rad_s'))), 0.20)
        self.turn_seconds = max(0.1, float(p('turn_seconds')))
        self.creep_seconds = max(0.1, float(p('creep_seconds')))
        self.max_avoidance = max(1.0, float(p('max_avoidance_s')))
        self.max_away_turn = max(1.0, float(p('max_away_turn_s')))
        self.trigger_samples = max(1, int(p('trigger_samples')))
        self.release_samples = max(1, int(p('release_samples')))
        self.permit_away_turn = bool(p('allow_verified_right_turn_away_from_left_ir'))

        self.flags = (False,) * 6
        self.contact = False
        self.hazard = False
        self.hits = 0
        self.clears = 0
        self.bumper_rx = None
        self.nav_cmd = None
        self.nav_rx = None
        self.route_state = ''
        self.route_active = False
        self.route_rx = None
        self.phase = 'CLEAR'
        self.phase_started = time.monotonic()
        self.event_started = None
        self.away_turn_started = None
        self.turn_dir = -1.0
        self.latched_stop = False
        self.last_status = None

        self.pub = self.create_publisher(Twist, '/obstacle_avoidance/cmd_vel', 10)
        self.ready_pub = self.create_publisher(Bool, '/obstacle_avoidance/ready', 10)
        self.status_pub = self.create_publisher(String, '/lab5/avoidance_status', 10)
        self.create_subscription(Bumper, str(p('bumper_topic')), self.on_bumper, 10)
        self.create_subscription(Twist, '/feedback/cmd_vel', self.on_nav_cmd, 10)
        self.create_subscription(String, '/lab5/route_state', self.on_route_state, 10)
        self.create_subscription(Bool, '/lab5/route_active', self.on_route_active, 10)
        self.create_timer(0.10, self.tick)
        self.get_logger().warn('Goal B avoidance active. Verified left-IR/right-turn exception: %s' %
                               ('ENABLED' if self.permit_away_turn else 'DISABLED'))

    def on_bumper(self, msg):
        self.bumper_rx = time.monotonic()
        self.flags = tuple(bool(getattr(msg, field)) for field in LIGHT_FIELDS)
        self.contact = bool(msg.is_left_pressed or msg.is_right_pressed)
        if self.contact:
            self.latched_stop = True
        detected = any(self.flags)
        if detected:
            self.hits += 1
            self.clears = 0
            if self.hits >= self.trigger_samples:
                self.hazard = True
        else:
            self.clears += 1
            self.hits = 0
            if self.clears >= self.release_samples:
                self.hazard = False

    def on_nav_cmd(self, msg):
        self.nav_cmd = msg
        self.nav_rx = time.monotonic()

    def on_route_state(self, msg):
        self.route_state = msg.data

    def on_route_active(self, msg):
        self.route_active = bool(msg.data)
        self.route_rx = time.monotonic()

    def publish_status(self, value):
        self.status_pub.publish(String(data=value))
        if value != self.last_status:
            self.get_logger().info(value)
            self.last_status = value

    def publish_zero(self):
        self.pub.publish(Twist())

    def tick(self):
        now = time.monotonic()
        sensor_fresh = self.bumper_rx is not None and now - self.bumper_rx < self.sensor_timeout
        self.ready_pub.publish(Bool(data=sensor_fresh))
        if not sensor_fresh:
            self.publish_zero()
            self.publish_status('STOP: /bumper data stale or missing')
            return
        if self.latched_stop:
            self.publish_zero()
            self.publish_status('STOP LATCHED: bumper contact or avoidance timeout; restart trial')
            return

        nav_fresh = self.nav_rx is not None and now - self.nav_rx < self.command_timeout
        route_fresh = self.route_rx is not None and now - self.route_rx < 0.4
        active = self.route_active and route_fresh
        desired = self.nav_cmd if nav_fresh else None
        b_turn = self.route_state.startswith('B TURN') and active

        # Navigation explicitly wants a clockwise in-place turn at B.
        # Do NOT autonomously turn left or creep forward around a hazard here.
        if b_turn:
            if self.contact:
                self.latched_stop = True
                self.publish_zero()
                self.publish_status('STOP LATCHED: physical bumper contact')
                return
            if self.hazard:
                left, center, right = light_hazard(self.flags)
                if can_yield_right_turn(self.flags, self.contact, desired,
                                        self.route_state, active, self.permit_away_turn):
                    if self.away_turn_started is None:
                        self.away_turn_started = now
                    if now - self.away_turn_started >= self.max_away_turn:
                        self.latched_stop = True
                        self.publish_zero()
                        self.publish_status('STOP LATCHED: B right-turn IR clearance did not recover')
                        return
                    # No high-priority command: mux's 250ms avoidance command
                    # freshness timeout hands control back to nav turning right.
                    self.phase = 'CLEAR'
                    self.event_started = None
                    self.publish_status('YIELD: B right turn away from LEFT-only IR (operator verified)')
                    return
                self.away_turn_started = None
                self.publish_zero()
                if center or right:
                    self.publish_status('BLOCKED: B turn has FRONT/RIGHT IR hazard; inspect clearance')
                elif left:
                    self.publish_status('BLOCKED: B turn has LEFT IR; clearance exception not authorized')
                else:
                    self.publish_status('BLOCKED: waiting for fresh B right-turn command')
                return
            # No sensor hazard; let normal closed-loop B-turn finish.
            self.phase = 'CLEAR'
            self.event_started = None
            self.away_turn_started = None
            self.publish_status('CLEAR: B right-turn controller has control')
            return

        # A->B DRIVE: avoid, then yield so goal controller recomputes error
        # from the current wheel-odometry pose (do not reset the goal).
        self.away_turn_started = None
        if self.phase == 'CLEAR':
            if not self.hazard:
                self.publish_status('CLEAR: yielding to odometry goal B')
                return
            left, center, right = light_hazard(self.flags)
            self.turn_dir = -1.0 if (sum(self.flags[:3]) >= sum(self.flags[3:])) else 1.0
            self.phase = 'TURN'
            self.phase_started = now
            self.event_started = now

        if self.event_started is not None and now - self.event_started > self.max_avoidance:
            self.latched_stop = True
            self.publish_zero()
            self.publish_status('STOP LATCHED: obstacle not cleared in bounded avoidance interval')
            return

        if self.phase == 'TURN':
            if now - self.phase_started >= self.turn_seconds:
                if self.hazard:
                    # Prevent driving forward into an active front/center hazard.
                    _, center, _ = light_hazard(self.flags)
                    if center:
                        self.publish_zero()
                        self.publish_status('BLOCKED: central IR hazard after safe turn')
                        return
                self.phase = 'CREEP'
                self.phase_started = now
            else:
                cmd = Twist()
                cmd.angular.z = self.turn_dir * self.turn_speed
                self.pub.publish(cmd)
                self.publish_status('AVOID: rotating away from detected IR obstacle')
                return

        if self.phase == 'CREEP':
            _, center, _ = light_hazard(self.flags)
            if center:
                self.publish_zero()
                self.publish_status('BLOCKED: front IR active; no forward creep')
                return
            if now - self.phase_started < self.creep_seconds:
                cmd = Twist()
                cmd.linear.x = self.creep_speed
                cmd.angular.z = self.turn_dir * self.creep_turn
                self.pub.publish(cmd)
                self.publish_status('AVOID: short slow arc away from wall')
                return
            # Finish maneuver. If still near obstacle, repeat a bounded turn
            # without resetting total hazard runtime.
            if self.hazard:
                self.phase = 'TURN'
                self.phase_started = now
                self.turn_dir = -1.0 if sum(self.flags[:3]) >= sum(self.flags[3:]) else 1.0
                self.publish_zero()
                self.publish_status('AVOID: obstacle persists; checking next bounded turn')
                return
            self.phase = 'CLEAR'
            self.event_started = None
            self.publish_status('RECOVERED: obstacle cleared; returning control to goal B')
            # Mux will discard last avoidance command after its 250ms timeout.
            return


def main(args=None):
    rclpy.init(args=args)
    node = GoalBAvoidance()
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
