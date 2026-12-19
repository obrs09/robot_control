"""Planar target frame from image-time AprilTag pose and short-term odometry.

No simulator truth or known target coordinates are used. tag_map +X is the
tag's outward normal projected on the floor; +Y is 90 degrees counterclockwise.
"""
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from lighting_tracking_interfaces.msg import TargetEstimate
from lighting_tag_perception.geometry import pose_matrix, transform_matrix


class TagLocalizer(Node):
    def __init__(self):
        super().__init__('tag_localizer')
        self.buffer = Buffer(cache_time=Duration(seconds=10.))
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.pending = None
        self.estimate = None
        self.stamp = -1
        self.received = 0.
        self.good = False
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ready = self.create_publisher(Bool, '/tag_localization/ready', retained)
        self.create_subscription(TargetEstimate, '/target/status', self.receive, retained)
        self.create_timer(.025, self.tick)

    def receive(self, msg):
        self.pending, self.received = msg, time.monotonic()

    def tick(self):
        msg = self.pending
        now = self.get_clock().now().nanoseconds
        valid = False
        try:
            if msg is None or not msg.valid or msg.header.frame_id != 'base_link' or time.monotonic()-self.received > .4:
                raise ValueError('missing_target')
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            if not 0 <= (now-stamp)/1e9 < .4:
                raise ValueError('stale_target')
            if stamp != self.stamp:
                old = transform_matrix(self.buffer.lookup_transform('odom', 'base_link', Time(nanoseconds=stamp)).transform)
                tag = old @ pose_matrix(msg.pose)
                if not np.all(np.isfinite(tag)) or np.linalg.norm(tag[:2, 2]) < .9:
                    raise ValueError('invalid_vertical_tag')
                candidate = np.array([tag[0, 3], tag[1, 3], math.atan2(tag[1, 2], tag[0, 2])])
                if self.estimate is None or stamp < self.stamp or (stamp-self.stamp)/1e9 > .5:
                    self.estimate = candidate
                else:
                    alpha = 1.-math.exp(-(stamp-self.stamp)/1e9/.12)
                    delta = candidate-self.estimate
                    delta[2] = math.atan2(math.sin(delta[2]), math.cos(delta[2]))
                    if np.linalg.norm(delta[:2]) > .4 or abs(delta[2]) > .3:
                        raise ValueError('localization_jump')
                    self.estimate += alpha*delta
                self.stamp = stamp
            current = self.buffer.lookup_transform('odom', 'base_link', Time())
            if (now-Time.from_msg(current.header.stamp).nanoseconds)/1e9 > .25:
                raise ValueError('stale_odometry')
            valid = self.estimate is not None
        except (ValueError, TransformException):
            pass
        # Retain the last map relationship for visualization during loss, but
        # do not claim localization is valid. Coordinator independently gates
        # velocity on this heartbeat AND live target/aim input timestamps.
        if self.estimate is not None:
            x, y, yaw = self.estimate
            c, s = math.cos(yaw), math.sin(yaw)
            tf = TransformStamped()
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id, tf.child_frame_id = 'tag_map', 'odom'
            tf.transform.translation.x = float(-c*x-s*y)
            tf.transform.translation.y = float(s*x-c*y)
            tf.transform.rotation.z, tf.transform.rotation.w = math.sin(-yaw/2), math.cos(-yaw/2)
            self.broadcaster.sendTransform(tf)
        self.ready.publish(Bool(data=valid))


def main():
    rclpy.init(); node = TagLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
