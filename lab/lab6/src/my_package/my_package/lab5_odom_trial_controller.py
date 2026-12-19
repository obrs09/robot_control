"""Supervised, odometry-only Lab 5 A-B-C-D-E maze trial.

This is NOT vision-corrected navigation. AprilTags serve only as detection
checkpoints. Use the original lab5_part2.launch.py after verifying a fixed
AprilTag map and the robot-to-camera calibration.

The only commanded output is /feedback/cmd_vel; the trial mux owns /cmd_vel.
The first-stage Goal B test runs A->B, turns right 90 degrees, and stops.
"""
import math
import time

import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from create_msgs.msg import Bumper
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


LEGS = [
    # Name, x, y, yaw after reaching goal, expected tag on this drive
    ('B', 0.8, 0.0, -math.pi / 2, -1),
    ('C', 0.8, -1.8, -math.pi, 1),
    ('D', -2.0, -1.8, math.pi / 2, 2),
    ('E', -2.0, -0.8, math.pi / 2, -1),
]


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def limit(value, bound):
    return max(-bound, min(bound, value))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def local_from_odom(odom_x, odom_y, odom_yaw, start):
    """Express wheel odometry in the start-relative frame A (x forward)."""
    x0, y0, yaw0 = start
    dx, dy = odom_x - x0, odom_y - y0
    c, s = math.cos(yaw0), math.sin(yaw0)
    return c * dx + s * dy, -s * dx + c * dy, wrap(odom_yaw - yaw0)


class MazeTrialController(Node):
    def __init__(self):
        super().__init__('lab5_odom_trial_controller')
        defaults = {
            'enable_motion': False,
            'max_legs': 1,
            'stop_before_final_turn': True,
            'max_runtime_s': 60.0,
            'max_leg_runtime_s': 75.0,
            'odom_timeout_s': 0.60,
            'bumper_timeout_s': 0.75,
            'max_linear_speed': 0.07,
            'max_angular_speed': 0.25,
            'linear_gain': 0.55,
            'heading_gain': 1.7,
            'turn_gain': 1.1,
            'position_tolerance_m': 0.055,
            'angle_tolerance_rad': 0.09,
            'max_cross_track_m': 0.40,
            'turn_recenter_distance_m': 0.12,
            'require_tag_checkpoints': True,
            'min_tag_observations': 3,
            'max_detection_age_s': 1.0,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        p = lambda k: self.get_parameter(k).value
        self.armed = bool(p('enable_motion'))
        self.max_legs = int(p('max_legs'))
        if not 1 <= self.max_legs <= len(LEGS):
            raise ValueError('max_legs must be 1, 2, 3, or 4')
        self.stop_before_final_turn = bool(p('stop_before_final_turn'))
        self.max_runtime = float(p('max_runtime_s'))
        self.max_leg_runtime = float(p('max_leg_runtime_s'))
        self.odom_timeout = float(p('odom_timeout_s'))
        self.bumper_timeout = float(p('bumper_timeout_s'))
        self.max_v = min(0.08, abs(float(p('max_linear_speed'))))
        self.max_w = min(0.30, abs(float(p('max_angular_speed'))))
        self.k_rho = float(p('linear_gain'))
        self.k_heading = float(p('heading_gain'))
        self.k_turn = float(p('turn_gain'))
        self.pos_tol = float(p('position_tolerance_m'))
        self.yaw_tol = float(p('angle_tolerance_rad'))
        self.max_cross_track = float(p('max_cross_track_m'))
        self.turn_recenter_distance = float(p('turn_recenter_distance_m'))
        self.require_tag = bool(p('require_tag_checkpoints'))
        self.min_tag = max(1, int(p('min_tag_observations')))
        self.max_detection_age = float(p('max_detection_age_s'))
        self.odom = None
        self.start = None
        self.pose = None
        self.odom_rx = None
        self.bumper_rx = None
        self.contact = False
        self.leg_index = 0
        self.phase = 'DRIVE'
        self.leg_start = (0.0, 0.0)
        self.tag_count = 0
        self.tag_last_seen = None
        self.tag_confirmed = False
        self.started_at = None
        self.leg_started_at = None
        self.halted_reason = None
        self.start_requested = False
        self.prev_state = None
        self.broadcaster = TransformBroadcaster(self)
        self.path = Path()
        self.path.header.frame_id = 'lab5_world'
        self.last_path_xy = None

        self.pub_cmd = self.create_publisher(Twist, '/feedback/cmd_vel', 10)
        self.pub_debug = self.create_publisher(Twist, '/lab5/debug_cmd_vel', 10)
        self.pub_active = self.create_publisher(Bool, '/lab5/route_active', 10)
        self.pub_state = self.create_publisher(String, '/lab5/route_state', 10)
        self.pub_source = self.create_publisher(String, '/lab5/pose_source', 10)
        self.pub_expected = self.create_publisher(Int32, '/lab5/expected_tag_id', 10)
        self.pub_pose = self.create_publisher(PoseStamped, '/lab5/current_pose', 10)
        self.pub_goal = self.create_publisher(PoseStamped, '/lab5/goal_pose', 10)
        self.pub_path = self.create_publisher(Path, '/lab5/trajectory', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.bumper_sub = self.create_subscription(Bumper, '/bumper', self.on_bumper, 10)
        self.detections_sub = self.create_subscription(AprilTagDetectionArray, '/detections', self.on_detections, 10)
        self.start_service = self.create_service(Trigger, '/lab5_trial/start', self.on_start)
        self.create_timer(0.1, self.tick)
        self.get_logger().warn(
            'ODOMETRY-ONLY MAZE TRIAL: camera detection is a checkpoint, NOT a '
            'world-pose correction. Motion %s; stage limit %d.' %
            ('ARMED' if self.armed else 'DISARMED', self.max_legs))

    def on_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_of(msg.pose.pose.orientation)
        raw = (float(p.x), float(p.y), yaw)
        self.odom = raw
        self.odom_rx = time.monotonic()
        if self.start is None:
            self.start = raw
            self.get_logger().info('Maze world A set at initial odometry pose.')
        self.pose = local_from_odom(*raw, self.start)

    def on_bumper(self, msg):
        self.bumper_rx = time.monotonic()
        self.contact = bool(msg.is_left_pressed or msg.is_right_pressed)
        if self.contact:
            self.halt('Physical bumper contact: trial stopped (latched)')

    def on_detections(self, msg):
        if self.halted_reason is not None or self.phase != 'DRIVE':
            return
        expected = LEGS[self.leg_index][4]
        if expected < 0:
            return
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        now_ns = self.get_clock().now().nanoseconds
        if stamp_ns <= 0 or not 0.0 <= (now_ns - stamp_ns)/1e9 <= self.max_detection_age:
            return
        if expected not in [int(tag.id) for tag in msg.detections]:
            return
        now = time.monotonic()
        if self.tag_last_seen is None or now - self.tag_last_seen > 1.0:
            self.tag_count = 0
        self.tag_last_seen = now
        self.tag_count += 1
        if self.tag_count >= self.min_tag and not self.tag_confirmed:
            self.tag_confirmed = True
            self.get_logger().info(
                'Observed AprilTag %d during leg %s (%d fresh detections). '
                'Using wheel odometry only for position.' %
                (expected, LEGS[self.leg_index][0], self.tag_count))

    def on_start(self, request, response):
        now = time.monotonic()
        ready = (self.armed and not self.start_requested and
                 self.halted_reason is None and self.pose is not None and
                 self.odom_rx is not None and now - self.odom_rx < self.odom_timeout and
                 self.bumper_rx is not None and now - self.bumper_rx < self.bumper_timeout and
                 not self.contact)
        response.success = bool(ready)
        if ready:
            self.start_requested = True
            response.message = 'START ACCEPTED: supervised odometry trial is active.'
            self.get_logger().warn(response.message)
        else:
            response.message = 'NOT STARTED: check enable_motion, odometry, bumper and prior stop.'
        return response

    def halt(self, reason):
        if self.halted_reason is None:
            self.halted_reason = reason
            self.get_logger().warn('MAZE TRIAL STOP: ' + reason)

    def pose_msg(self, x, y, yaw, stamp):
        p = PoseStamped()
        p.header.frame_id = 'lab5_world'
        p.header.stamp = stamp
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z = math.sin(yaw / 2.0)
        p.pose.orientation.w = math.cos(yaw / 2.0)
        return p

    def publish_world_tf(self):
        if self.start is None:
            return
        x0, y0, yaw0 = self.start
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'lab5_world'
        tf.transform.translation.x = x0
        tf.transform.translation.y = y0
        tf.transform.rotation.z = math.sin(yaw0 / 2.0)
        tf.transform.rotation.w = math.cos(yaw0 / 2.0)
        self.broadcaster.sendTransform(tf)

    def publish_pose(self, gx, gy, gyaw):
        if self.pose is None:
            return
        stamp = self.get_clock().now().to_msg()
        x, y, yaw = self.pose
        msg = self.pose_msg(x, y, yaw, stamp)
        self.pub_pose.publish(msg)
        self.pub_goal.publish(self.pose_msg(gx, gy, gyaw, stamp))
        if self.last_path_xy is None or math.hypot(x-self.last_path_xy[0], y-self.last_path_xy[1]) > 0.02:
            self.path.poses.append(msg)
            self.path.poses = self.path.poses[-2000:]
            self.last_path_xy = (x, y)
        self.path.header.stamp = stamp
        self.pub_path.publish(self.path)

    def tick(self):
        now = time.monotonic()
        cmd = Twist()
        is_active = False
        source = 'ODOM_TRIAL'
        if self.leg_index >= self.max_legs and self.halted_reason is None:
            self.halt('Stage limit reached; stop and inspect robot position')

        if self.odom_rx is None or now - self.odom_rx > self.odom_timeout:
            source = 'STOP: missing/stale /odom'
        elif self.bumper_rx is None or now - self.bumper_rx > self.bumper_timeout:
            source = 'STOP: missing/stale /bumper'
        elif self.contact:
            self.halt('Physical bumper contact')
            source = 'STOP: bumper contact'
        elif self.halted_reason is None and self.armed and self.start_requested:
            if self.started_at is None:
                self.started_at = now
                self.leg_started_at = now
            if now - self.started_at > self.max_runtime:
                self.halt('Overall runtime limit exceeded')
            elif now - self.leg_started_at > self.max_leg_runtime:
                self.halt('Leg runtime limit exceeded')
            else:
                is_active = True
                cmd = self.compute_command(now)
                if self.halted_reason is not None:
                    is_active = False
                    cmd = Twist()
        elif not self.armed:
            source = 'DRY_RUN: no motor command'
        elif not self.start_requested:
            source = 'WAIT: call /lab5_trial/start after preflight checks'
        if self.halted_reason is not None:
            source = 'STOP: ' + self.halted_reason
        name, gx, gy, gyaw, tag_id = LEGS[min(self.leg_index, len(LEGS)-1)]
        self.pub_expected.publish(Int32(data=tag_id if self.halted_reason is None else -1))
        state = ('STOP: ' + self.halted_reason if self.halted_reason is not None else
                 'WAIT START' if self.armed and not self.start_requested else
                 '%s %s (tag %s)' % (name, self.phase, tag_id if tag_id > 0 else 'none'))
        self.pub_state.publish(String(data=state))
        self.pub_source.publish(String(data=source))
        self.pub_active.publish(Bool(data=is_active and self.halted_reason is None))
        self.publish_pose(gx, gy, gyaw)
        self.publish_world_tf()
        self.pub_debug.publish(cmd)
        # No trial driving command is sent while disabled or unhealthy.
        if is_active and self.halted_reason is None:
            self.pub_cmd.publish(cmd)
        elif self.armed:
            self.pub_cmd.publish(Twist())
        if state != self.prev_state:
            self.prev_state = state
            self.get_logger().info('Route state: ' + state)

    def compute_command(self, now):
        cmd = Twist()
        x, y, yaw = self.pose
        name, gx, gy, goal_yaw, tag = LEGS[self.leg_index]
        if self.phase == 'DRIVE':
            # Stop if obstacle avoidance has displaced robot too far sideways
            # from the planned straight segment. No map-based collision avoidance.
            sx, sy = self.leg_start
            vx, vy = gx-sx, gy-sy
            length = math.hypot(vx, vy)
            if length > 0:
                cross = abs(vx*(y-sy) - vy*(x-sx))/length
                if cross > self.max_cross_track:
                    self.halt('Off-course cross-track error %.2f m' % cross)
                    return Twist()
            dx, dy = gx-x, gy-y
            rho = math.hypot(dx, dy)
            if rho <= self.pos_tol:
                if tag > 0 and self.require_tag and not self.tag_confirmed:
                    self.halt('At %s but required Tag %d was not seen; inspect setup' % (name, tag))
                    return Twist()
                if self.leg_index + 1 >= self.max_legs and self.stop_before_final_turn:
                    self.halt('Reached %s; stopped before next turn' % name)
                    return Twist()
                if self.leg_index == len(LEGS)-1:
                    self.halt('Reached final goal E')
                    return Twist()
                self.phase = 'TURN'
                self.get_logger().info('Reached %s: beginning right turn' % name)
                return Twist()
            heading = math.atan2(dy, dx)
            alpha = wrap(heading-yaw)
            if abs(alpha) > 0.60:
                cmd.angular.z = limit(self.k_heading*alpha, self.max_w)
            else:
                cmd.linear.x = min(self.max_v, max(0.025, self.k_rho*rho))
                cmd.angular.z = limit(self.k_heading*alpha, self.max_w)
        else:
            # If an avoidance maneuver displaced the robot away from B,
            # return to B's original position before trying the final turn.
            rho = math.hypot(gx-x, gy-y)
            if rho > self.turn_recenter_distance:
                self.phase = 'DRIVE'
                self.get_logger().warn(
                    'Avoidance displaced robot %.3f m from %s; re-approaching original goal' %
                    (rho, name))
                return Twist()
            err = wrap(goal_yaw-yaw)
            if abs(err) <= self.yaw_tol:
                self.leg_index += 1
                self.phase = 'DRIVE'
                self.tag_count = 0
                self.tag_confirmed = False
                self.tag_last_seen = None
                self.leg_start = (gx, gy)
                self.leg_started_at = now
                if self.leg_index >= self.max_legs:
                    self.halt('Stage limit reached after %s turn' % name)
                return Twist()
            cmd.angular.z = limit(self.k_turn*err, self.max_w)
            if abs(cmd.angular.z) < 0.10:
                cmd.angular.z = math.copysign(0.10, err)
        return cmd


def main(args=None):
    rclpy.init(args=args)
    node = MazeTrialController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Publish zero on shutdown; mux also stops after route heartbeat expires.
        for _ in range(5):
            node.pub_active.publish(Bool(data=False))
            node.pub_cmd.publish(Twist())
            time.sleep(0.03)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
