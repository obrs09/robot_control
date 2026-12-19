"""Show the actual lamp ray, target-plane footprint and requested lighting point."""
from collections import OrderedDict
import json
import math
import time

import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from geometry_msgs.msg import Point
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from lighting_tracking_interfaces.msg import TargetEstimate
from lighting_tag_perception.geometry import pose_matrix, transform_matrix

from .beam_geometry import solve_beam


def point(xyz):
    return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))


class IlluminationBeam(Node):
    def __init__(self):
        super().__init__('illumination_beam')
        defaults = {'fixed_frame': 'odom', 'base_frame': 'base_link',
                    'light_frame': 'light_frame', 'target_timeout': .45,
                    'transform_timeout': .2, 'half_angle_deg': 5.,
                    'ring_samples': 48, 'max_distance': 10., 'update_rate': 20.}
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        self.cfg = {name: self.get_parameter(name).value for name in defaults}
        if (not .1 <= self.cfg['half_angle_deg'] <= 30. or
                not 12 <= self.cfg['ring_samples'] <= 256 or
                not .05 <= self.cfg['target_timeout'] <= 2. or
                not .01 <= self.cfg['transform_timeout'] <= 1. or
                not .1 <= self.cfg['max_distance'] <= 50. or
                not 1. <= self.cfg['update_rate'] <= 60.):
            raise ValueError('Invalid beam configuration')
        self.add_on_set_parameters_callback(self.check_parameters)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, '/lighting/markers', retained)
        self.status_pub = self.create_publisher(String, '/lighting/beam_status', retained)
        self.create_subscription(TargetEstimate, '/target/status',
                                 lambda msg: self.receive('plane', msg), retained)
        self.create_subscription(TargetEstimate, '/lighting/target',
                                 lambda msg: self.receive('desired', msg), retained)
        self.buffer = Buffer(cache_time=Duration(seconds=10.))
        self.listener = TransformListener(self.buffer, self)
        self.messages = {'plane': OrderedDict(), 'desired': OrderedDict()}
        self.last_stamp = {'plane': -1, 'desired': -1}
        self.reason = 'waiting_for_target'
        self.last_ros_time = self.get_clock().now().nanoseconds
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1. / self.cfg['update_rate'], self.tick, clock=self.clock)

    def check_parameters(self, parameters):
        # Launch-time settings remain fixed for reproducible footprint measurements.
        if any(p.name in self.cfg for p in parameters):
            return SetParametersResult(successful=False, reason='beam_configuration_is_startup_only')
        return SetParametersResult(successful=True)

    def receive(self, source, message):
        if not message.valid or message.header.frame_id != self.cfg['base_frame']:
            self.messages[source].clear()
            self.reason = message.reason if not message.valid else 'unexpected_target_frame'
            self.clear(self.reason)
            return
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        # Repeated retained or republished messages must not renew their wall lifetime.
        if stamp <= self.last_stamp[source]:
            return
        self.last_stamp[source] = stamp
        self.messages[source][stamp] = (message, time.monotonic())
        while len(self.messages[source]) > 12:
            self.messages[source].popitem(last=False)

    def base_status(self, valid=False, reason='waiting_for_target'):
        return {'valid': valid, 'reason': reason, 'frame_id': self.cfg['fixed_frame'],
                'source_stamp_ns': None, 'origin': None, 'axis': None, 'hit': None,
                'desired_point': None, 'plane_center': None, 'plane_normal': None,
                'position_error_m': None, 'pointing_error_rad': None,
                'half_angle_deg': self.cfg['half_angle_deg'], 'footprint_clipped': None,
                'footprint_ring': None}

    def publish_status(self, status):
        self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))

    def clear(self, reason):
        marker = Marker()
        marker.action = Marker.DELETEALL
        self.marker_pub.publish(MarkerArray(markers=[marker]))
        self.publish_status(self.base_status(reason=reason))

    def tick(self):
        now = self.get_clock().now().nanoseconds
        if now < self.last_ros_time:
            for pending in self.messages.values():
                pending.clear()
            self.last_stamp = {'plane': -1, 'desired': -1}
            self.reason = 'clock_reset'
        self.last_ros_time = now
        try:
            matches = set(self.messages['plane']).intersection(self.messages['desired'])
            if not matches:
                raise ValueError(self.reason)
            stamp = max(matches)
            plane, plane_received = self.messages['plane'][stamp]
            desired, desired_received = self.messages['desired'][stamp]
            age = (now - stamp) / 1e9
            wall_age = time.monotonic() - min(plane_received, desired_received)
            if age < -.1 or age > self.cfg['target_timeout'] or wall_age > self.cfg['target_timeout']:
                raise ValueError('stale_target')
            if plane.tag_id != desired.tag_id:
                raise ValueError('target_id_mismatch')
            historical = self.buffer.lookup_transform(self.cfg['fixed_frame'], self.cfg['base_frame'],
                                                      Time(nanoseconds=stamp))
            light = self.buffer.lookup_transform(self.cfg['fixed_frame'], self.cfg['light_frame'], Time())
            tf_age = (now - Time.from_msg(light.header.stamp).nanoseconds) / 1e9
            if tf_age < -.1 or tf_age > self.cfg['transform_timeout']:
                raise ValueError('stale_light_transform')
            historical_matrix = transform_matrix(historical.transform)
            plane_matrix = historical_matrix @ pose_matrix(plane.pose)
            desired_base = np.array([desired.pose.position.x, desired.pose.position.y,
                                     desired.pose.position.z])
            desired_odom = historical_matrix[:3, :3] @ desired_base + historical_matrix[:3, 3]
            light_matrix = transform_matrix(light.transform)
            solution = solve_beam(light_matrix[:3, 3], light_matrix[:3, 0],
                                  plane_matrix[:3, 3], plane_matrix[:3, 2], desired_odom,
                                  self.cfg['half_angle_deg'], self.cfg['ring_samples'],
                                  self.cfg['max_distance'])
            status = self.base_status(valid=True, reason='projected')
            status.update(source_stamp_ns=stamp, origin=solution.origin.tolist(),
                          axis=solution.axis.tolist(), hit=solution.hit.tolist(),
                          desired_point=solution.desired.tolist(), plane_center=solution.center.tolist(),
                          plane_normal=solution.normal.tolist(), position_error_m=solution.position_error,
                          pointing_error_rad=solution.pointing_error,
                          footprint_clipped=any(p is None for p in solution.ring),
                          footprint_ring=[p.tolist() if p is not None else None for p in solution.ring])
            self.marker_pub.publish(self.markers(solution))
            self.publish_status(status)
            self.reason = 'waiting_for_paired_target'
        except (ValueError, TransformException, FloatingPointError) as error:
            self.clear(str(error) if isinstance(error, ValueError) else 'waiting_for_transform')

    def markers(self, solution):
        def make(identifier, kind, color):
            result = Marker()
            result.header.frame_id = self.cfg['fixed_frame']
            result.header.stamp = self.get_clock().now().to_msg()
            result.ns, result.id = 'illumination', identifier
            result.type, result.action = kind, Marker.ADD
            result.pose.orientation.w = 1.
            result.color.r, result.color.g, result.color.b, result.color.a = color
            result.lifetime = Duration(seconds=.3).to_msg()
            return result

        cone = make(0, Marker.TRIANGLE_LIST, (.1, .75, 1., .10))
        spot = make(1, Marker.TRIANGLE_LIST, (1., .85, .15, .18))
        outline = make(2, Marker.LINE_LIST, (1., .85, .15, .9))
        cone.scale.x = cone.scale.y = cone.scale.z = 1.
        spot.scale.x = spot.scale.y = spot.scale.z = 1.
        outline.scale.x = .008
        for i, a in enumerate(solution.ring):
            b = solution.ring[(i + 1) % len(solution.ring)]
            if a is not None and b is not None:
                cone.points.extend(point(p) for p in (solution.origin, a, b))
                spot.points.extend(point(p) for p in (solution.hit, a, b))
                outline.points.extend(point(p) for p in (a, b))
        ray = make(3, Marker.ARROW, (.1, .75, 1., .95))
        ray.scale.x, ray.scale.y, ray.scale.z = .012, .03, .06
        ray.points = [point(solution.origin), point(solution.hit)]
        hit = make(4, Marker.SPHERE, (1., .85, .15, 1.))
        hit.pose.position = point(solution.hit)
        hit.scale.x = hit.scale.y = hit.scale.z = .04
        desired = make(5, Marker.SPHERE, (.1, 1., .3, 1.))
        desired.pose.position = point(solution.desired)
        desired.scale.x = desired.scale.y = desired.scale.z = .035
        error = make(6, Marker.LINE_LIST, (1., .3, .1, 1.))
        error.points = [point(solution.hit), point(solution.desired)]
        error.scale.x = .01
        label = make(7, Marker.TEXT_VIEW_FACING, (1., 1., 1., 1.))
        label.pose.position = point(solution.desired + np.array([0., 0., .25]))
        label.scale.z = .065
        label.text = (f'Spot error: {100. * solution.position_error:.1f} cm\n'
                      f'Geometric beam ({self.cfg["half_angle_deg"]:g} deg half-angle)')
        return MarkerArray(markers=[cone, spot, outline, ray, hit, desired, error, label])


def main():
    rclpy.init()
    node = IlluminationBeam()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
