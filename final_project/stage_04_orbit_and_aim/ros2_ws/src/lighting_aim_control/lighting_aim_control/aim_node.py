"""Image-time pose -> odom -> current base -> lamp-axis look-at proposal."""
from copy import deepcopy
import math
from pathlib import Path
import time
import numpy as np
import yaml
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker, MarkerArray
from lighting_tracking_interfaces.msg import TargetEstimate
from lighting_aim_interfaces.msg import AimCommand, AimStatus, MastStatus
from lighting_tag_perception.geometry import transform_matrix
from lighting_aim_control.kinematics import look_at, pointing_error, move_point


class AimController(Node):
    def __init__(self):
        super().__init__('aim_controller')
        defaults = {'control_rate': 20., 'target_timeout': .5, 'transform_timeout': .2,
                    'filter_time_constant': .10, 'min_target_distance': .35,
                    'base_frame': 'base_link', 'fixed_frame': 'odom',
                    'pivot_frame': 'lamp_link', 'light_frame': 'light_frame'}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.cfg = {key: self.get_parameter(key).value for key in defaults}
        limits = yaml.safe_load((Path(get_package_share_directory('lighting_description'))/'config/robot.yaml').read_text())['joints']
        self.pan_limits = (limits['pan_joint']['lower'], limits['pan_joint']['upper'])
        self.tilt_limits = (limits['tilt_joint']['lower'], limits['tilt_joint']['upper'])
        self.buffer = Buffer(cache_time=Duration(seconds=10.))
        self.listener = TransformListener(self.buffer, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TargetEstimate, '/target/status', self.receive_target, qos)
        self.create_subscription(MastStatus, '/mast/status', self.receive_mode, qos)
        self.command_pub = self.create_publisher(AimCommand, '/aim/command', 1)
        self.status_pub = self.create_publisher(AimStatus, '/aim/status', qos)
        self.marker_pub = self.create_publisher(MarkerArray, '/aim/markers', 1)
        self.pending = None
        self.target = None
        self.reason = 'waiting_for_target'
        self.mode = 'manual'
        self.last_ros_time = self.get_clock().now().nanoseconds
        self.create_timer(1./self.cfg['control_rate'], self.tick)

    def receive_mode(self, message):
        self.mode = message.mode

    def receive_target(self, message):
        if not message.valid or message.header.frame_id != self.cfg['base_frame']:
            self.pending = self.target = None
            self.reason = message.reason if not message.valid else 'unexpected_target_frame'
            return
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if self.target is not None and stamp <= self.target[1]:
            return
        xyz = np.array([message.pose.position.x, message.pose.position.y, message.pose.position.z])
        if not np.all(np.isfinite(xyz)):
            self.pending = self.target = None
            self.reason = 'invalid_target'
            return
        self.pending = (xyz, stamp, time.monotonic())

    def update_target(self, now):
        if self.pending is None:
            return
        point, stamp, received = self.pending
        if (now-stamp)/1e9 > self.cfg['target_timeout'] or stamp > now+100000000:
            self.pending = None
            self.reason = 'stale_target'
            return
        try:
            historical = self.buffer.lookup_transform(self.cfg['fixed_frame'], self.cfg['base_frame'],
                                                      Time(nanoseconds=stamp))
            odom_point = move_point(transform_matrix(historical.transform), point)
        except TransformException:
            self.reason = 'waiting_for_target_transform'
            return
        if self.target is not None:
            old_point, old_stamp, _ = self.target
            dt = (stamp-old_stamp)/1e9
            if 0 < dt < self.cfg['target_timeout']:
                alpha = 1. - math.exp(-dt/max(.001, self.cfg['filter_time_constant']))
                odom_point = old_point + alpha*(odom_point-old_point)
        self.target = (odom_point, stamp, received)
        self.pending = None
        self.reason = 'tracking'

    def tick(self):
        now_msg = self.get_clock().now()
        now = now_msg.nanoseconds
        if now < self.last_ros_time:
            self.pending = self.target = None
            self.reason = 'clock_reset'
        self.last_ros_time = now
        self.update_target(now)
        command = AimCommand()
        command.header.stamp = now_msg.to_msg()
        command.header.frame_id = self.cfg['base_frame']
        status = AimStatus()
        status.header = deepcopy(command.header)
        status.mode = self.mode
        status.reason = self.reason
        marker_array = MarkerArray()
        try:
            if self.target is None:
                raise ValueError(self.reason)
            odom_point, stamp, received = self.target
            age = (now-stamp)/1e9
            status.target_age_sec = age
            if age < -.1 or age > self.cfg['target_timeout'] or time.monotonic()-received > self.cfg['target_timeout']:
                raise ValueError('stale_target')
            current = self.buffer.lookup_transform(self.cfg['base_frame'], self.cfg['fixed_frame'], Time())
            pivot = self.buffer.lookup_transform(self.cfg['base_frame'], self.cfg['pivot_frame'], Time())
            light = self.buffer.lookup_transform(self.cfg['base_frame'], self.cfg['light_frame'], Time())
            for transform in (current, pivot, light):
                tf_age = (now-Time.from_msg(transform.header.stamp).nanoseconds)/1e9
                if tf_age > self.cfg['transform_timeout'] or tf_age < -.1:
                    raise ValueError('stale_transform')
            target_base = move_point(transform_matrix(current.transform), odom_point)
            pivot_xyz = transform_matrix(pivot.transform)[:3, 3]
            light_matrix = transform_matrix(light.transform)
            solution = look_at(target_base, pivot_xyz, self.pan_limits, self.tilt_limits,
                               self.cfg['min_target_distance'])
            error = pointing_error(light_matrix, target_base)
            command.valid = status.valid = True
            command.limited = status.limited = solution.limited
            command.reason = status.reason = 'joint_limit' if solution.limited else 'tracking'
            command.target_stamp = Time(nanoseconds=stamp).to_msg()
            command.pan_rad = status.desired_pan_rad = solution.pan
            command.tilt_rad = status.desired_tilt_rad = solution.tilt
            status.pointing_error_rad = error
            status.target_base = Point(x=float(target_base[0]), y=float(target_base[1]), z=float(target_base[2]))
            arrow = Marker()
            arrow.header = deepcopy(command.header)
            arrow.ns, arrow.id, arrow.type, arrow.action = 'light_axis', 0, Marker.ARROW, Marker.ADD
            origin, axis = light_matrix[:3, 3], light_matrix[:3, 0]
            length = float(np.clip(np.dot(target_base-origin, axis), .2, 6.))
            endpoint = origin+length*axis
            arrow.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in (origin, endpoint)]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = .018, .045, .07
            aligned = error < math.radians(2.) and not solution.limited
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = (0.1, 1., .2, .9) if aligned else (1., .55, .05, .9)
            label = Marker()
            label.header = deepcopy(command.header)
            label.ns, label.id, label.type, label.action = 'light_axis', 1, Marker.TEXT_VIEW_FACING, Marker.ADD
            label.pose.position = Point(x=float(origin[0]), y=float(origin[1]), z=float(origin[2]+.32))
            label.pose.orientation.w = 1.
            label.scale.z = .10
            label.color.r = label.color.g = label.color.b = label.color.a = 1.
            label.text = f'{self.mode.upper()}\n{math.degrees(error):.1f} deg'
            marker_array.markers = [arrow, label]
        except (ValueError, TransformException) as error:
            command.reason = status.reason = str(error) if isinstance(error, ValueError) else 'waiting_for_transform'
            clear = Marker()
            clear.action = Marker.DELETEALL
            marker_array.markers = [clear]
        self.command_pub.publish(command)
        self.status_pub.publish(status)
        self.marker_pub.publish(marker_array)


def main():
    rclpy.init()
    node = AimController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

