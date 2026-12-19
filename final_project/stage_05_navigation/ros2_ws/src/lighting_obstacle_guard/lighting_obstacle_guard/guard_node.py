"""All base requests pass through lidar protection before the existing guard.

The node consumes scans, velocity feedback and TF only. It has no world model
coordinates, Gazebo services, or simulator-truth input.
"""
import math
import time
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker, MarkerArray
from lighting_navigation_interfaces.msg import ObstacleStatus
from lighting_tag_perception.geometry import transform_matrix
from lighting_obstacle_guard.geometry import Settings, scan_points, evaluate, swept_clearance


class ObstacleGuard(Node):
    def __init__(self):
        super().__init__('obstacle_guard')
        defaults = dict(scan_timeout=.4, command_timeout=.3, feedback_timeout=.35,
                        transform_timeout=.25, radius=.34, stand_off=.15, slow_band=.55,
                        reaction_time=.35, brake_acceleration=.5)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.cfg = {k: self.get_parameter(k).value for k in defaults}
        if not all(math.isfinite(v) and v > 0 for v in self.cfg.values()):
            raise ValueError('All protection settings must be finite and positive')
        self.shape = Settings(**{k: self.cfg[k] for k in
                              ('radius', 'stand_off', 'slow_band', 'reaction_time', 'brake_acceleration')})
        self.buffer = Buffer(cache_time=Duration(seconds=5.))
        self.listener = TransformListener(self.buffer, self)
        self.scan, self.scan_at, self.scan_error = None, 0., 'waiting_scan'
        self.command, self.command_at = (0., 0.), 0.
        self.feedback, self.feedback_at = None, 0.
        self.stop_state = None
        self.latched, self.latch_reason, self.blocked_command = False, '', (0., 0.)
        self.armed = False
        self.last_tick = time.monotonic()
        self.last_clock = self.get_clock().now().nanoseconds
        self.last_scan_stamp = -1
        self.world_scan = None
        self.scale = 0.
        self.status = None
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(Twist, '/base/safe_cmd_vel', 1)
        self.permit_pub = self.create_publisher(Bool, '/navigation/motion_permitted', retained)
        self.status_pub = self.create_publisher(ObstacleStatus, '/navigation/status', retained)
        self.markers = self.create_publisher(MarkerArray, '/navigation/markers', 1)
        self.create_subscription(LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, '/base/selected_cmd_vel', self.receive_command, 1)
        self.create_subscription(Odometry, '/base_controller/odom', self.receive_feedback, 5)
        self.create_subscription(Bool, '/control/emergency_stopped', self.receive_stop, retained)
        self.create_service(Trigger, '/navigation/reset_stop', self.reset)
        self.permit_pub.publish(Bool(data=False))
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive_scan(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp == self.last_scan_stamp:
            return  # duplicates must not refresh the wall watchdog
        self.scan_at = time.monotonic()
        try:
            if msg.header.frame_id != 'lidar_link':
                raise ValueError('unexpected_scan_frame')
            if stamp < self.last_scan_stamp:
                raise ValueError('out_of_order_scan')
            self.last_scan_stamp = stamp
            self.scan = (stamp, scan_points(msg))
            self.scan_error = ''
        except ValueError as error:
            self.scan, self.scan_error = None, str(error)

    def receive_command(self, msg):
        if not all(math.isfinite(v) for v in (msg.linear.x, msg.angular.z)):
            self.latch('invalid_velocity')
            self.command, self.command_at = (0., 0.), 0.
            return
        self.command = (float(np.clip(msg.linear.x, -.25, .25)), float(np.clip(msg.angular.z, -.7, .7)))
        self.command_at = time.monotonic()

    def receive_feedback(self, msg):
        values = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        if msg.child_frame_id == 'base_link' and all(math.isfinite(v) for v in values):
            self.feedback, self.feedback_at = (Time.from_msg(msg.header.stamp).nanoseconds, values), time.monotonic()

    def receive_stop(self, msg):
        previous = self.stop_state
        self.stop_state = msg.data
        if msg.data or previous is not False:
            self.command, self.command_at = (0., 0.), time.monotonic()

    def latch(self, reason):
        if not self.latched:
            self.blocked_command = self.command
            self.latch_reason = reason
        self.latched = True
        self.scale = 0.
        self.output.publish(Twist())
        self.permit_pub.publish(Bool(data=False))

    def observation(self):
        wall, now = time.monotonic(), self.get_clock().now().nanoseconds
        if self.scan is None:
            raise ValueError(self.scan_error)
        stamp, points = self.scan
        age = (now-stamp)/1e9
        if not -.05 <= age <= self.cfg['scan_timeout'] or wall-self.scan_at > self.cfg['scan_timeout']:
            raise ValueError('scan_timeout')
        if self.feedback is None or wall-self.feedback_at > self.cfg['feedback_timeout']:
            raise ValueError('feedback_timeout')
        if not -.05 <= (now-self.feedback[0])/1e9 <= self.cfg['feedback_timeout']:
            raise ValueError('feedback_timeout')
        if wall-self.command_at > self.cfg['command_timeout']:
            raise ValueError('command_timeout')
        current = self.buffer.lookup_transform('odom', 'base_link', Time())
        if not -.05 <= (now-Time.from_msg(current.header.stamp).nanoseconds)/1e9 <= self.cfg['transform_timeout']:
            raise ValueError('transform_timeout')
        try:
            old = self.buffer.lookup_transform('odom', 'lidar_link', Time(nanoseconds=stamp))
            world_scan = transform_matrix(old.transform)
            world_points = points @ world_scan[:3, :3].T + world_scan[:3, 3]
            self.world_scan = (stamp, world_points, self.scan_at)
        except TransformException:
            # Scan/TF delivery order may differ by a few milliseconds. Keep
            # only the previous fresh transformed scan; never renew its stamp.
            if self.world_scan is None:
                raise
            old_stamp, world_points, received = self.world_scan
            age = (now-old_stamp)/1e9
            if not 0 <= age <= self.cfg['scan_timeout'] or wall-received > self.cfg['scan_timeout']:
                raise
        world_base = transform_matrix(current.transform)
        base_points = (world_points-world_base[:3, 3]) @ world_base[:3, :3]
        return base_points[:, :2], age, self.feedback[1]

    def reset(self, request, response):
        try:
            if self.stop_state is not False:
                raise ValueError('Reset emergency stop first')
            points, _, velocity = self.observation()
            if max(abs(v) for v in (*self.command, *velocity)) > .015:
                raise ValueError('Release movement keys and stop the base before reset')
            _, _, nearest = evaluate(points, (0., 0.), velocity, self.shape)
            corridor = swept_clearance(points, *self.blocked_command, self.shape)
            if nearest < .25 or (self.latch_reason == 'obstacle_stop' and corridor < self.shape.stand_off+self.shape.slow_band):
                raise ValueError('Obstacle still occupies the protected path; move it away first')
            self.latched, self.latch_reason = False, ''
            self.scale = 0.
            self.command, self.command_at = (0., 0.), time.monotonic()
            response.success, response.message = True, 'Protection reset. Start a new arc explicitly.'
        except (ValueError, TransformException) as error:
            response.success, response.message = False, str(error)
        return response

    def tick(self):
        wall, now = time.monotonic(), self.get_clock().now().nanoseconds
        if self.armed and (wall-self.last_tick > .35 or now < self.last_clock):
            self.latch('guard_timer_or_clock_reset')
        self.last_tick, self.last_clock = wall, now
        status = ObstacleStatus()
        status.header.stamp, status.header.frame_id = self.get_clock().now().to_msg(), 'base_link'
        status.requested_linear_mps, status.requested_angular_rps = self.command
        linear, angular = 0., 0.
        try:
            points, age, measured = self.observation()
            status.scan_valid, status.scan_age_sec = True, age
            wanted_scale, clearance, nearest = evaluate(points, self.command, measured, self.shape)
            status.clearance_m, status.nearest_surface_m = clearance, nearest
            if self.stop_state is not False:
                self.scale = 0.
                status.state, status.reason = 'emergency_stop', 'Emergency stop or waiting for its state'
            else:
                self.armed = True
                if wanted_scale == 0.:
                    self.latch('obstacle_stop')
                if self.latched:
                    status.state, status.reason = 'stopped', self.latch_reason
                else:
                    # Slow down immediately, restore speed gradually. Both
                    # components get the SAME factor, preserving arc curvature.
                    self.scale = min(wanted_scale, self.scale+.10)
                    linear, angular = (v*self.scale for v in self.command)
                    status.motion_permitted = True
                    status.state = 'slowing' if wanted_scale < .999 else 'clear'
                    status.reason = 'Obstacle in swept path' if wanted_scale < .999 else 'Scan and path clear'
        except (ValueError, TransformException) as error:
            reason = str(error) if isinstance(error, ValueError) else 'transform_unavailable'
            self.scale = 0.
            if self.armed and self.stop_state is False:
                self.latch(reason)
            status.state, status.reason = ('stopped' if self.latched else 'waiting_input'), (self.latch_reason or reason)
            if self.stop_state is not False:
                status.state, status.reason = 'emergency_stop', 'Emergency stop or waiting for its state'
        status.stop_latched, status.speed_scale = self.latched, self.scale
        status.output_linear_mps, status.output_angular_rps = linear, angular
        output = Twist()
        output.linear.x, output.angular.z = linear, angular
        self.output.publish(output)
        self.permit_pub.publish(Bool(data=status.motion_permitted))
        self.status_pub.publish(status)
        self.status = status
        self.publish_marker(status)

    def publish_marker(self, status):
        label = Marker()
        label.header = status.header
        label.ns, label.id, label.type, label.action = 'obstacle_protection', 0, Marker.TEXT_VIEW_FACING, Marker.ADD
        label.pose.position.z, label.pose.orientation.w = .68, 1.
        label.scale.z, label.color.a = .10, 1.
        label.color.r, label.color.g, label.color.b = ((1., .15, .1) if not status.motion_permitted else
                                                       (1., .7, .05) if status.state == 'slowing' else (.1, 1., .3))
        label.text = f'{status.state.upper()}\n{status.reason}'
        ring = Marker()
        ring.header, ring.ns, ring.id = status.header, 'obstacle_protection', 1
        ring.type, ring.action, ring.pose.orientation.w = Marker.LINE_STRIP, Marker.ADD, 1.
        ring.scale.x, ring.color = .018, label.color
        radius = self.shape.radius+self.shape.stand_off
        ring.points = [Point(x=radius*math.cos(a), y=radius*math.sin(a), z=.03) for a in np.linspace(-math.pi, math.pi, 73)]
        self.markers.publish(MarkerArray(markers=[label, ring]))


def main():
    rclpy.init()
    node = ObstacleGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
