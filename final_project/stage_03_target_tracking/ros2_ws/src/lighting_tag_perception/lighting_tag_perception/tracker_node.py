"""Select one tag and transform at image time; stale data never become commands."""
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
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from visualization_msgs.msg import Marker, MarkerArray
from lighting_tracking_interfaces.msg import TagDetectionArray, TargetEstimate
from lighting_tag_perception.geometry import pose_matrix, transform_matrix, fill_pose


class TargetTracker(Node):
    def __init__(self):
        super().__init__('target_tracker')
        for key, value in {'target_id': 0, 'base_frame': 'base_link',
                           'optical_frame': 'camera_optical_frame', 'timeout_sec': .75}.items():
            self.declare_parameter(key, value)
        self.target_id = self.get_parameter('target_id').value
        self.base = self.get_parameter('base_frame').value
        self.optical = self.get_parameter('optical_frame').value
        self.timeout = float(self.get_parameter('timeout_sec').value)
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('timeout_sec must be positive')
        self.buffer = Buffer(cache_time=Duration(seconds=10.))
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(TargetEstimate, '/target/status', retained)
        self.visible_pub = self.create_publisher(Bool, '/target/visible', retained)
        self.pose_pub = self.create_publisher(PoseStamped, '/target/pose', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/target/markers', 10)
        self.create_subscription(TagDetectionArray, '/tags/detections', self.on_detections, 10)
        self.pending = None
        self.received_at = None
        self.last_stamp = -1
        self.status = TargetEstimate()
        self.invalidate('waiting_for_image')
        # Wall-clock watchdog still runs if /clock or the camera freezes.
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def invalidate(self, reason, header=None):
        status = TargetEstimate()
        status.header.frame_id = self.base
        status.header.stamp = deepcopy(header.stamp) if header else self.get_clock().now().to_msg()
        status.tag_id, status.reason = self.target_id, reason
        status.pose.orientation.w = 1.
        self.status = status
        self.status_pub.publish(status)
        self.visible_pub.publish(Bool(data=False))
        marker = Marker()
        marker.action = Marker.DELETEALL
        self.markers_pub.publish(MarkerArray(markers=[marker]))

    def on_detections(self, array):
        stamp = Time.from_msg(array.header.stamp).nanoseconds
        now = self.get_clock().now().nanoseconds
        self.pending = None
        if array.header.frame_id != self.optical:
            self.invalidate('unexpected_camera_frame', array.header)
            return
        if stamp <= self.last_stamp or stamp > now + 100000000:
            self.invalidate('out_of_order_or_future_image', array.header)
            return
        self.last_stamp = stamp
        self.received_at = time.monotonic()
        if (now - stamp) / 1e9 > self.timeout:
            self.invalidate('stale_image', array.header)
            return
        selected = [d for d in array.detections if d.id == self.target_id]
        if len(selected) != 1:
            self.invalidate('target_not_found' if not selected else 'duplicate_target_id', array.header)
            return
        self.pending = (array.header, selected[0], time.monotonic())
        self.try_transform()

    def try_transform(self):
        if self.pending is None:
            return
        header, detection, received = self.pending
        if time.monotonic() - received > self.timeout:
            self.pending = None
            self.invalidate('transform_timeout', header)
            return
        age = (self.get_clock().now().nanoseconds - Time.from_msg(header.stamp).nanoseconds) / 1e9
        if age > self.timeout or age < -.1:
            self.pending = None
            self.invalidate('stale_image' if age > self.timeout else 'out_of_order_or_future_image', header)
            return
        try:
            transform = self.buffer.lookup_transform(self.base, header.frame_id, Time.from_msg(header.stamp))
            matrix = transform_matrix(transform.transform) @ pose_matrix(detection.pose)
            if not np.all(np.isfinite(matrix)) or not math.isfinite(detection.reprojection_error_px):
                raise ValueError('Nonfinite observation')
        except TransformException:
            # Image/TF delivery order varies. Keep the last *fresh* estimate
            # until the pending transform arrives, without republishing its
            # pose or changing its measurement timestamp. Otherwise a short
            # TF delay would falsely announce target loss on every frame.
            last_age = (self.get_clock().now().nanoseconds - Time.from_msg(self.status.header.stamp).nanoseconds) / 1e9
            if not self.status.valid or last_age > self.timeout or last_age < -.1:
                self.invalidate('waiting_for_transform', header)
            return
        except ValueError:
            self.pending = None
            self.invalidate('invalid_pose', header)
            return
        self.pending = None
        status = TargetEstimate()
        status.header = deepcopy(header)
        status.header.frame_id = self.base
        status.valid, status.reason, status.tag_id = True, 'tracking', self.target_id
        fill_pose(status.pose, matrix)
        x, y, z = matrix[:3, 3]
        status.range_m = float(np.linalg.norm(matrix[:3, 3]))
        status.bearing_rad = math.atan2(y, x)
        status.elevation_rad = math.atan2(z, math.hypot(x, y))
        status.reprojection_error_px = detection.reprojection_error_px
        self.status = status
        self.status_pub.publish(status)
        self.visible_pub.publish(Bool(data=True))
        self.pose_pub.publish(PoseStamped(header=status.header, pose=status.pose))
        tag_tf = TransformStamped()
        tag_tf.header = deepcopy(status.header)
        tag_tf.child_frame_id = 'target_tag'
        tag_tf.transform.translation.x = float(x)
        tag_tf.transform.translation.y = float(y)
        tag_tf.transform.translation.z = float(z)
        tag_tf.transform.rotation = deepcopy(status.pose.orientation)
        self.broadcaster.sendTransform(tag_tf)
        marker = Marker()
        marker.header = deepcopy(status.header)
        marker.ns, marker.id, marker.type, marker.action = 'target', 0, Marker.SPHERE, Marker.ADD
        marker.pose = deepcopy(status.pose)
        marker.scale.x = marker.scale.y = marker.scale.z = .12
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = .1, 1., .1, 1.
        self.markers_pub.publish(MarkerArray(markers=[marker]))

    def tick(self):
        if self.received_at is not None and time.monotonic() - self.received_at > self.timeout:
            self.pending = None
            self.invalidate('image_timeout')
        else:
            self.try_transform()


def main():
    rclpy.init()
    node = TargetTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

