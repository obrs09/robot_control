"""Finite front arcs using live AprilTag estimates and existing lamp tracking.

This node alone selects manual/autonomous base commands upstream of the existing
command guard. Simulator truth is deliberately not subscribed to by this module.
"""
from copy import deepcopy
import math
import time
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Point, Twist
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker, MarkerArray
from lighting_tracking_interfaces.msg import TargetEstimate
from lighting_aim_interfaces.msg import AimStatus, MastStatus
from lighting_orbit_interfaces.msg import OrbitStatus
from lighting_orbit_interfaces.srv import RunOrbit
from lighting_tag_perception.geometry import pose_matrix, transform_matrix
from lighting_orbit_control.base_mux import BaseMux
from lighting_orbit_control.polar import (
    wrap, validate_request, check_front_arc, radial_entry, circle_command, brake_speed)


class OrbitController(Node):
    def __init__(self):
        super().__init__('orbit_controller')
        defaults = {'input_timeout': .35, 'target_timeout': .5, 'transform_timeout': .2,
                    'front_sector_deg': 45., 'front_stop_deg': 50.,
                    'max_pointing_error_deg': 12., 'radius_tolerance': .04,
                    'angle_tolerance_deg': .5, 'front_filter_time_constant': .2,
                    'input_resume_grace': .6, 'require_clearance': False}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.cfg = {k: self.get_parameter(k).value for k in defaults}
        self.buffer = Buffer(cache_time=Duration(seconds=10.))
        self.listener = TransformListener(self.buffer, self)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.aim = self.mast = self.target = None
        self.aim_at = self.mast_at = self.target_at = 0.
        self.stopped = None
        self.clearance, self.clearance_at = False, 0.
        self.mux = BaseMux()
        self.active = self.complete = self.success = False
        self.state, self.reason = 'idle', 'Ready for an explicit arc request'
        self.request_id = 0
        self.radius, self.speed, self.sweep, self.direction = 2., .15, math.radians(30), 1
        self.progress = self.front_angle = self.measured_radius = 0.
        self.anchor = self.normal_yaw = self.start_polar = None
        self.filtered_front = self.front_stamp = self.start_front = None
        self.path = []
        self.last_clock = self.get_clock().now().nanoseconds
        self.last_tick_wall = time.monotonic()
        self.request_started = 0.
        self.paused_at = self.resume_state = None
        self.output = self.create_publisher(Twist, '/base/selected_cmd_vel', 1)
        self.status_pub = self.create_publisher(OrbitStatus, '/orbit/status', retained)
        self.marker_pub = self.create_publisher(MarkerArray, '/orbit/markers', 1)
        self.create_subscription(AimStatus, '/aim/status', self.receive_aim, retained)
        self.create_subscription(MastStatus, '/mast/status', self.receive_mast, retained)
        self.create_subscription(TargetEstimate, '/target/status', self.receive_target, retained)
        self.create_subscription(Bool, '/control/emergency_stopped', self.receive_stop, retained)
        self.create_subscription(Bool, '/navigation/motion_permitted', self.receive_clearance, retained)
        self.create_subscription(Twist, '/teleop/cmd_vel', self.receive_manual, 1)
        self.create_subscription(Bool, '/teleop/takeover', self.receive_takeover, 10)
        self.create_service(RunOrbit, '/orbit/run', self.run_request)
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive_aim(self, msg):
        self.aim, self.aim_at = msg, time.monotonic()

    def receive_clearance(self, msg):
        self.clearance, self.clearance_at = msg.data, time.monotonic()
        if self.cfg['require_clearance'] and not msg.data and self.active:
            self.finish('stopped', 'obstacle_or_navigation_stop')

    def receive_mast(self, msg):
        self.mast, self.mast_at = msg, time.monotonic()

    def receive_target(self, msg):
        self.target, self.target_at = msg, time.monotonic()

    def receive_stop(self, msg):
        self.stopped = msg.data
        if self.stopped:
            self.finish('stopped', 'emergency_stop')
        self.mux.clear()  # reset never restores an old manual or automatic command

    def receive_manual(self, msg):
        takeover = self.mux.receive(msg.linear.x, msg.angular.z, time.monotonic())
        if self.active and takeover:
            self.finish('cancelled', 'keyboard_takeover')
            # The event that cancelled autonomy is also the new manual command.
            self.mux.receive(msg.linear.x, msg.angular.z, time.monotonic())

    def receive_takeover(self, msg):
        if msg.data and self.active:
            # Events and Twist travel on different topics and can arrive in
            # either order. Once manual, do not erase the accompanying key's
            # fresh Twist when its event arrives later.
            self.finish('cancelled', 'keyboard_takeover')

    def finish(self, state, reason, success=False):
        if self.active:
            self.active, self.complete, self.success = False, True, success
            self.state, self.reason = state, reason
        self.paused_at = self.resume_state = None
        self.mux.clear()
        self.output.publish(Twist())

    def inputs_reason(self):
        if self.cfg.get('require_clearance', False) and (
                not self.clearance or time.monotonic()-self.clearance_at > self.cfg['input_timeout']):
            return 'navigation_clearance_unavailable'
        if self.stopped is not False:
            return 'emergency_stop' if self.stopped else 'waiting_safety'
        now, wall = self.get_clock().now().nanoseconds, time.monotonic()
        for name in ('aim', 'mast', 'target'):
            msg = getattr(self, name)
            timeout = self.cfg['target_timeout'] if name == 'target' else self.cfg['input_timeout']
            if msg is None or wall-getattr(self, name+'_at') > timeout:
                return 'stale_'+name
            age = (now-Time.from_msg(msg.header.stamp).nanoseconds)/1e9
            if age < -.1 or age > self.cfg['target_timeout']:
                return 'stale_'+name
        if self.mast.mode != 'auto' or self.aim.mode != 'auto':
            return 'aim_not_enabled'
        if self.mast.emergency_stopped or not self.mast.safety_ready:
            return 'mast_not_ready'
        if not self.target.valid:
            return self.target.reason
        if not self.aim.valid:
            return self.aim.reason
        if self.target.header.frame_id != 'base_link' or self.aim.header.frame_id != 'base_link':
            return 'unexpected_target_frame'
        if self.aim.limited:
            return 'lamp_joint_limit'
        values = (self.aim.target_base.x, self.aim.target_base.y, self.aim.target_base.z,
                  self.aim.target_age_sec, self.aim.pointing_error_rad)
        if not all(math.isfinite(v) for v in values):
            return 'nonfinite_target'
        if not -.1 <= self.aim.target_age_sec <= self.cfg['target_timeout']:
            return 'stale_target'
        if self.aim.pointing_error_rad > math.radians(self.cfg['max_pointing_error_deg']):
            return 'lamp_not_aligned'
        if self.mast.state != 'auto_tracking':
            return 'mast_not_tracking'
        return ''

    def geometry(self):
        tf = self.buffer.lookup_transform('odom', 'base_link', Time())
        age = (self.get_clock().now().nanoseconds-Time.from_msg(tf.header.stamp).nanoseconds)/1e9
        if not -.1 <= age <= self.cfg['transform_timeout']:
            raise ValueError('stale_transform')
        matrix = transform_matrix(tf.transform)
        relative = np.array([self.aim.target_base.x, self.aim.target_base.y, self.aim.target_base.z])
        center = matrix[:3, :3] @ relative + matrix[:3, 3]
        self.measured_radius = float(np.linalg.norm(relative[:2]))
        historical = self.buffer.lookup_transform('odom', 'base_link', Time.from_msg(self.target.header.stamp))
        tag = transform_matrix(historical.transform) @ pose_matrix(self.target.pose)
        if not np.all(np.isfinite(tag)) or np.linalg.norm(tag[:2, 2]) < .9:
            raise ValueError('This controller requires a roughly vertical tag')
        # Re-anchor on EVERY image. Odom is only used across the short camera
        # latency; freezing an odom target would confuse wheel slip with motion.
        # Rigid inverse: R^T (p_base-p_tag). A general 4x4 inverse needlessly
        # wakes BLAS workers for this tiny problem and delays camera callbacks.
        tag_base_position = tag[:3, :3].T @ (matrix[:3, 3]-tag[:3, 3])
        front = math.atan2(tag_base_position[0], tag_base_position[2])
        stamp = Time.from_msg(self.target.header.stamp).nanoseconds
        if self.front_stamp is None or stamp < self.front_stamp or (stamp-self.front_stamp)/1e9 > .5:
            self.filtered_front = front
        elif stamp > self.front_stamp:
            dt = (stamp-self.front_stamp)/1e9
            alpha = 1.-math.exp(-dt/self.cfg['front_filter_time_constant'])
            self.filtered_front = wrap(self.filtered_front+alpha*wrap(front-self.filtered_front))
        self.front_stamp = stamp
        self.front_angle = self.filtered_front
        self.normal_yaw = math.atan2(tag[1, 2], tag[0, 2])
        return matrix, relative, center

    def run_request(self, request, response):
        response.request_id = self.request_id
        if not request.start:
            self.finish('cancelled', 'stop_requested')
            response.accepted, response.message = True, 'Base stopped; lamp tracking remains enabled'
            return response
        try:
            if self.active:
                raise ValueError('An arc is already active; stop it before starting another')
            validate_request(request.radius_m, request.speed_mps, request.angle_rad, request.direction)
            reason = self.inputs_reason()
            if reason:
                raise ValueError(reason)
            if self.aim.pointing_error_rad > math.radians(3.):
                raise ValueError('Wait for the lamp to settle before starting')
            matrix, relative, center = self.geometry()
            if not 1.2 <= self.measured_radius <= 4.5:
                raise ValueError('Initial target distance must be 1.2 to 4.5 m')
            polar = math.atan2(matrix[1, 3]-center[1], matrix[0, 3]-center[0])
            front = self.front_angle
            check_front_arc(front, request.angle_rad, request.direction,
                            math.radians(self.cfg['front_sector_deg']))
            self.anchor = center.copy()
            self.radius, self.speed = request.radius_m, request.speed_mps
            self.sweep, self.direction = request.angle_rad, request.direction
            self.progress, self.front_angle = 0., front
            self.start_polar = polar
            self.start_front = front
            self.path = []
            self.request_id += 1
            self.active, self.complete, self.success = True, False, False
            self.paused_at = self.resume_state = None
            self.state, self.reason = 'approaching', 'Adjusting radius while facing the tag'
            self.request_started = self.get_clock().now().nanoseconds/1e9
            self.mux.clear()
            response.accepted, response.request_id = True, self.request_id
            response.message = 'Arc accepted; approach, align, orbit, then stop'
        except (ValueError, TransformException) as error:
            response.accepted, response.message = False, str(error)
        return response

    def autonomous_command(self):
        reason = self.inputs_reason()
        if reason:
            raise ValueError(reason)
        matrix, relative, center = self.geometry()
        x, y = map(float, relative[:2])
        self.anchor = center.copy()
        polar = math.atan2(matrix[1, 3]-center[1], matrix[0, 3]-center[0])
        self.start_polar = self.normal_yaw+self.start_front
        if abs(self.front_angle) > math.radians(self.cfg['front_stop_deg']):
            raise ValueError('front_sector_boundary')
        if self.measured_radius < 1.15:
            raise ValueError('target_too_close')
        elapsed = self.get_clock().now().nanoseconds/1e9-self.request_started
        if elapsed > 80.+3.*self.radius*self.sweep/self.speed:
            raise ValueError('motion_timeout')
        self.path.append(Point(x=float(matrix[0, 3]), y=float(matrix[1, 3]), z=.04))
        self.path = self.path[-4000:]
        if self.state == 'approaching':
            command = radial_entry(x, y, self.radius)
            if abs(self.measured_radius-self.radius) < self.cfg['radius_tolerance'] and abs(command.bearing_error) < .10:
                self.state, self.reason = 'aligning', 'Turning tangent to the circle'
            return command.linear, command.angular
        if self.state == 'aligning':
            command = circle_command(x, y, self.radius, self.speed, self.direction, align=True)
            if abs(command.bearing_error) < .06:
                check_front_arc(self.front_angle, self.sweep, self.direction,
                                math.radians(self.cfg['front_sector_deg']))
                self.start_polar = polar
                self.start_front = self.front_angle
                self.state, self.reason = 'orbiting', 'Following the requested front arc'
            return command.linear, command.angular
        self.progress = self.direction*wrap(self.front_angle-self.start_front)
        if self.progress < math.radians(-5):
            raise ValueError('wrong_orbit_direction')
        remaining = self.sweep-self.progress
        if remaining <= math.radians(self.cfg['angle_tolerance_deg']):
            self.finish('completed', 'Requested angle reached', success=True)
            return 0., 0.
        speed = brake_speed(self.speed, remaining, self.radius)
        command = circle_command(x, y, self.radius, speed, self.direction)
        return command.linear, command.angular

    def publish_status(self, linear, angular):
        msg = OrbitStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        for field in ('active', 'state', 'reason', 'request_id', 'complete', 'success', 'direction'):
            setattr(msg, field, getattr(self, field))
        msg.radius_m, msg.measured_radius_m = self.radius, self.measured_radius
        msg.requested_angle_rad, msg.progress_rad = self.sweep, self.progress
        msg.front_angle_rad, msg.linear_mps, msg.angular_rps = self.front_angle, linear, angular
        self.status_pub.publish(msg)
        if self.anchor is None:
            return
        markers = []
        for index, (ns, color, points) in enumerate([
            ('requested_arc', (0.1, .65, 1.), [Point(
                x=float(self.anchor[0]+self.radius*math.cos(a)),
                y=float(self.anchor[1]+self.radius*math.sin(a)), z=.03)
                for a in np.linspace(self.start_polar, self.start_polar+self.direction*self.sweep, 81)]),
            ('driven_path', (1., .65, .05), self.path)]):
            marker = Marker()
            marker.header = deepcopy(msg.header)
            marker.ns, marker.id, marker.type, marker.action = ns, index, Marker.LINE_STRIP, Marker.ADD
            marker.pose.orientation.w = 1.
            marker.scale.x = .025
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = *color, 1.
            marker.points = points
            markers.append(marker)
        self.marker_pub.publish(MarkerArray(markers=markers))

    def tick(self):
        wall = time.monotonic()
        if wall-self.last_tick_wall > self.cfg['input_timeout']:
            self.finish('stopped', 'controller_timer_gap')
        self.last_tick_wall = wall
        now = self.get_clock().now().nanoseconds
        if now < self.last_clock:
            self.finish('stopped', 'clock_reset')
        self.last_clock = now
        if self.active:
            if self.paused_at is not None:
                if wall-self.paused_at > self.cfg['input_resume_grace']:
                    self.finish('stopped', self.reason)
                    self.publish_status(0., 0.)
                    return
                self.state = self.resume_state
            try:
                linear, angular = self.autonomous_command()
            except (ValueError, TransformException) as error:
                reason = str(error) if isinstance(error, ValueError) else 'transform_unavailable'
                transient = reason in {
                    'stale_target', 'stale_aim', 'stale_mast', 'stale_transform',
                    'mast_not_tracking', 'transform_unavailable', 'waiting_for_transform',
                    'waiting_for_target_transform', 'image_timeout', 'stale_image', 'transform_timeout'}
                if transient:
                    if self.paused_at is None:
                        self.paused_at, self.resume_state = wall, self.state
                    self.state, self.reason = 'waiting_input', reason
                    if wall-self.paused_at > self.cfg['input_resume_grace']:
                        self.finish('stopped', reason)
                else:
                    self.finish('stopped', reason)
                linear, angular = 0., 0.
            else:
                # Resume only after BOTH inputs and image/current transforms
                # succeeded. Repeated TF failures must not restart the grace.
                if self.paused_at is not None:
                    self.paused_at = self.resume_state = None
                    self.reason = 'Fresh inputs restored; continuing the arc'
        else:
            linear, angular = self.mux.output(time.monotonic(), self.stopped is False)
        command = Twist()
        command.linear.x, command.angular.z = linear, angular
        self.output.publish(command)
        self.publish_status(linear, angular)


def main():
    rclpy.init()
    node = OrbitController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # rclpy signal handling may invalidate the context between ok() and
        # publish(); the downstream wall-clock command guard stops stale input.
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
