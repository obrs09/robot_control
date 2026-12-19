"""Select an illumination point without changing the navigation landmark.

Only the stage-4 aim input is remapped from /target/status to /lighting/target.
Both point coordinates and timestamps remain in the source observation frame.
"""
from copy import deepcopy
import json
import math
import time

import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from lighting_orbit_interfaces.msg import OrbitStatus
from lighting_tracking_interfaces.msg import TargetEstimate
from lighting_tag_perception.geometry import pose_matrix
from .target_math import FreshSample, illumination_point, stationary_twist, validate_offsets


class IlluminationTarget(Node):
    def __init__(self):
        super().__init__('illumination_target')
        self.declare_parameter('offset_right_m', .15)
        self.declare_parameter('offset_up_m', .10)
        self.offsets = validate_offsets(self.get_parameter('offset_right_m').value,
                                        self.get_parameter('offset_up_m').value)
        self.source = self.orbit = self.odom = None
        self.source_gate, self.orbit_gate, self.odom_gate = (FreshSample() for _ in range(3))
        self.source_reason = 'waiting_for_target'
        self.pending_new_observation = False
        self.last_clock_ns = self.get_clock().now().nanoseconds
        self.output = None
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.target_pub = self.create_publisher(TargetEstimate, '/lighting/target', retained)
        self.status_pub = self.create_publisher(String, '/lighting/target_status', retained)
        self.create_subscription(TargetEstimate, '/target/status', self.receive_target, retained)
        self.create_subscription(OrbitStatus, '/orbit/status', self.receive_orbit, retained)
        self.create_subscription(Odometry, '/base_controller/odom', self.receive_odom,
                                 qos_profile_sensor_data)
        self.add_on_set_parameters_callback(self.change_offsets)
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.publish_invalid('waiting_for_target')

    def clocks(self):
        now, wall = self.get_clock().now().nanoseconds, time.monotonic()
        if now < self.last_clock_ns - 100000000:
            self.source = self.orbit = self.odom = None
            self.source_gate, self.orbit_gate, self.odom_gate = (FreshSample() for _ in range(3))
            self.source_reason = 'clock_reset_waiting_for_target'
            self.pending_new_observation = False
            self.publish_invalid(self.source_reason)
        self.last_clock_ns = now
        return now, wall

    def receive_target(self, msg):
        now, wall = self.clocks()
        if not msg.valid:
            self.source = deepcopy(msg)
            self.source_reason = 'source_' + (msg.reason or 'invalid')
            self.publish_invalid(self.source_reason, msg)
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        accepted, reason = self.source_gate.accept(stamp, now, wall)
        if not accepted:
            # In particular, duplicates do not refresh a frozen camera feed or
            # restore a pose invalidated by target loss / an offset change.
            if reason != 'duplicate_or_out_of_order_stamp':
                self.source_reason = 'source_' + reason
                self.publish_invalid(self.source_reason, msg)
            return
        self.source = deepcopy(msg)
        self.pending_new_observation = False
        if msg.header.frame_id != 'base_link':
            self.source_reason = 'unexpected_target_frame'
            self.publish_invalid(self.source_reason, msg)
            return
        try:
            self.geometry(self.offsets)
        except (ValueError, TypeError, OverflowError) as exc:
            self.source_reason = 'invalid_target_geometry: ' + str(exc)
            self.publish_invalid(self.source_reason, msg)
            return
        self.source_reason = ''
        self.publish_target()

    def receive_orbit(self, msg):
        now, wall = self.clocks()
        accepted, _ = self.orbit_gate.accept(Time.from_msg(msg.header.stamp).nanoseconds,
                                             now, wall)
        if accepted or msg.active:
            # A duplicate active message can make the guard more conservative,
            # but a duplicate idle message cannot erase an active observation.
            self.orbit = deepcopy(msg)

    def receive_odom(self, msg):
        now, wall = self.clocks()
        accepted, _ = self.odom_gate.accept(Time.from_msg(msg.header.stamp).nanoseconds,
                                           now, wall)
        if accepted or not self.is_stationary(msg):
            self.odom = deepcopy(msg)

    @staticmethod
    def is_stationary(msg):
        twist = msg.twist.twist
        return stationary_twist([twist.linear.x, twist.linear.y, twist.linear.z],
                                [twist.angular.x, twist.angular.y, twist.angular.z])

    def geometry(self, offsets):
        matrix = pose_matrix(self.source.pose)
        if not np.all(np.isfinite(matrix)) or not math.isfinite(self.source.reprojection_error_px):
            raise ValueError('nonfinite target pose or quality')
        return illumination_point(matrix[:3, 3], matrix[:3, 2], *offsets)

    def change_offsets(self, parameters):
        requested = {p.name: p for p in parameters
                     if p.name in ('offset_right_m', 'offset_up_m')}
        if not requested:
            return SetParametersResult(successful=True)
        if any(p.type_ != Parameter.Type.DOUBLE for p in requested.values()):
            return SetParametersResult(successful=False, reason='offset parameters must be doubles')
        try:
            offsets = validate_offsets(
                requested['offset_right_m'].value if 'offset_right_m' in requested else self.offsets[0],
                requested['offset_up_m'].value if 'offset_up_m' in requested else self.offsets[1])
        except ValueError as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        if offsets == self.offsets:
            return SetParametersResult(successful=True)
        now, wall = self.clocks()
        if self.orbit is None or self.orbit_gate.reason(now, wall):
            reason = 'fresh orbit status required before changing offsets'
        elif self.orbit.active:
            reason = 'cannot change offsets while an orbit is active'
        elif self.odom is None or self.odom_gate.reason(now, wall):
            reason = 'fresh odometry required before changing offsets'
        elif not self.is_stationary(self.odom):
            reason = 'stop the base before changing offsets'
        elif (self.source is None or not self.source.valid or self.source_reason
              or self.source_gate.reason(now, wall)):
            reason = 'a fresh valid AprilTag observation is required'
        else:
            try:
                self.geometry(offsets)
            except (ValueError, TypeError, OverflowError) as exc:
                return SetParametersResult(successful=False, reason=str(exc))
            self.offsets = offsets
            # The stage-4 controller rejects duplicate observation stamps.
            # Invalidate, then resume only on a genuinely new camera sample.
            self.pending_new_observation = True
            self.publish_invalid('offset_changed_waiting_for_observation', self.source)
            return SetParametersResult(successful=True)
        return SetParametersResult(successful=False, reason=reason)

    def publish_target(self):
        point, right, up, normal = self.geometry(self.offsets)
        msg = deepcopy(self.source)
        msg.valid, msg.reason = True, 'illumination_point_tracking'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, point)
        msg.range_m = float(np.linalg.norm(point))
        msg.bearing_rad = math.atan2(point[1], point[0])
        msg.elevation_rad = math.atan2(point[2], math.hypot(point[0], point[1]))
        self.output = msg
        self.target_pub.publish(msg)
        self.publish_status(msg, point=point, axes=(right, up, normal))

    def publish_invalid(self, reason, source=None):
        msg = TargetEstimate()
        source = source if source is not None else self.source
        if source is not None:
            msg.header, msg.tag_id = deepcopy(source.header), source.tag_id
        else:
            msg.header.frame_id = 'base_link'
        msg.valid, msg.reason, msg.pose.orientation.w = False, reason, 1.
        self.output = msg
        self.target_pub.publish(msg)
        self.publish_status(msg)

    def publish_status(self, msg, point=None, axes=None):
        status = {
            'valid': msg.valid, 'reason': msg.reason,
            'offset_right_m': self.offsets[0], 'offset_up_m': self.offsets[1],
            'frame_id': msg.header.frame_id,
            'source_stamp_ns': Time.from_msg(msg.header.stamp).nanoseconds,
            'tag_id': msg.tag_id, 'point_base': None if point is None else point.tolist(),
            'plane_pose': None, 'right_base': None, 'up_base': None, 'normal_base': None,
        }
        if msg.valid:
            p, q = self.source.pose.position, self.source.pose.orientation
            status['plane_pose'] = {'position': [p.x, p.y, p.z],
                                    'orientation_xyzw': [q.x, q.y, q.z, q.w]}
            for name, axis in zip(('right_base', 'up_base', 'normal_base'), axes):
                status[name] = axis.tolist()
        self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))

    def tick(self):
        now, wall = self.clocks()
        reason = self.source_reason
        if self.source is None:
            reason = reason or 'waiting_for_target'
        elif not self.source.valid:
            reason = reason or 'source_invalid'
        elif self.source_gate.reason(now, wall):
            reason = 'source_' + self.source_gate.reason(now, wall)
        elif self.pending_new_observation:
            reason = 'offset_changed_waiting_for_observation'
        if reason and (self.output is None or self.output.valid or self.output.reason != reason):
            self.publish_invalid(reason)


def main(args=None):
    rclpy.init(args=args)
    node = IlluminationTarget()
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
