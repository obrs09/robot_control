#!/usr/bin/env python3
"""Lab 5 Part 2: estimate O_T_R from a fixed AprilTag and camera TF.

ROS 2 Humble; stand-alone rclpy executable.  NO robot motion commands.

Frames and transform conventions:
    O_T_R = O_T_M @ inverse(C_T_M) @ inverse(R_T_C)

    O: fixed vision world (initial robot pose, if initialized that way)
    R: robot base_link convention (X forward, Y left, Z up)
    C: camera OPTICAL frame (X right, Y down, Z forward)
    M: AprilTag '1', PnP convention (X right, Y up, Z outward)

The detector publishes C_T_M on /tf. The stored R_T_C is a
single-pose ESTIMATE until independently validated / averaged.
"""

import math
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import Bool, Float64MultiArray, MultiArrayDimension


def make_transform(xyz, q_xyzw):
    """Convert translation and ROS xyzw quaternion into a proper 4x4 matrix."""
    t = np.asarray(xyz, dtype=float)
    q = np.asarray(q_xyzw, dtype=float)
    if t.shape != (3,) or q.shape != (4,):
        raise ValueError('Expected translation [x,y,z] and quaternion [x,y,z,w]')
    if not np.isfinite(t).all() or not np.isfinite(q).all():
        raise ValueError('Non-finite translation or quaternion')
    n = np.linalg.norm(q)
    if n < 1e-12:
        raise ValueError('Invalid zero-length quaternion')
    x, y, z, w = q / n

    rot = np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ])
    mat = np.eye(4, dtype=float)
    mat[:3, :3] = rot
    mat[:3, 3] = t
    return mat


def inverse_transform(mat):
    """Inverse of a rigid transform (avoids a general 4x4 inverse)."""
    inv = np.eye(4, dtype=float)
    rot = mat[:3, :3]
    inv[:3, :3] = rot.T
    inv[:3, 3] = -rot.T @ mat[:3, 3]
    return inv


def matrix_to_quaternion(mat):
    """Convert an orthonormal 3x3 matrix into a normalized ROS xyzw quaternion."""
    r = mat[:3, :3]
    trace = float(np.trace(r))
    if trace > 0.0:
        s = 2.0 * math.sqrt(1.0 + trace)
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * math.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2]))
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
        w = (r[2, 1] - r[1, 2]) / s
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(max(0.0, 1.0 + r[1, 1] - r[0, 0] - r[2, 2]))
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
        w = (r[0, 2] - r[2, 0]) / s
    else:
        s = 2.0 * math.sqrt(max(0.0, 1.0 + r[2, 2] - r[0, 0] - r[1, 1]))
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
        w = (r[1, 0] - r[0, 1]) / s
    q = np.array([x, y, z, w], dtype=float)
    return q / np.linalg.norm(q)


class VisionPoseEstimator(Node):
    def __init__(self):
        super().__init__('vision_pose_estimator')

        self.declare_parameter('world_frame', 'vision_world')
        self.declare_parameter('camera_frame', 'camera')
        self.declare_parameter('tag_frame', '1')
        self.declare_parameter('estimated_robot_frame', 'vision_base_link')
        self.declare_parameter('camera_translation', [-0.016502, -0.045506, 0.216786])
        self.declare_parameter('camera_quaternion', [-0.508030, 0.463027, -0.507030, 0.520031])
        self.declare_parameter('tag_translation', [1.0, 0.0, 0.11])
        self.declare_parameter('tag_quaternion', [0.5, -0.5, -0.5, 0.5])
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('max_tag_age_sec', 0.5)
        self.declare_parameter('publish_visualization_tf', True)

        param = lambda name: self.get_parameter(name).value
        self.world_frame = str(param('world_frame'))
        self.camera_frame = str(param('camera_frame'))
        self.tag_frame = str(param('tag_frame'))
        self.estimated_robot_frame = str(param('estimated_robot_frame'))
        self.max_age = float(param('max_tag_age_sec'))
        rate = float(param('publish_rate_hz'))
        self.publish_viz_tf = bool(param('publish_visualization_tf'))
        if rate <= 0 or self.max_age <= 0:
            raise ValueError('publish_rate_hz and max_tag_age_sec must be positive')
        if len({self.world_frame, self.camera_frame, self.tag_frame,
                self.estimated_robot_frame}) != 4:
            raise ValueError('All four frame names must be different')
        if self.estimated_robot_frame == 'base_link':
            raise ValueError('Do not publish a second parent for base_link')

        self.T_R_C = make_transform(
            param('camera_translation'), param('camera_quaternion'))
        self.T_O_M = make_transform(
            param('tag_translation'), param('tag_quaternion'))
        self.T_C_R = inverse_transform(self.T_R_C)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_viz_tf else None

        self.pose_pub = self.create_publisher(PoseStamped, '/vision/pose', 10)
        self.matrix_pub = self.create_publisher(Float64MultiArray, '/vision/T_O_R', 10)
        self.valid_pub = self.create_publisher(Bool, '/vision/pose_valid', 10)

        self._last_stamp_ns = None
        self._last_info_log = 0.0
        self._last_warning_log = 0.0
        self._was_valid = False
        self.create_timer(1.0 / rate, self.update_pose)

        self.get_logger().info(
            f'Looking up {self.camera_frame} <- {self.tag_frame}; '
            f'publishing O_T_R in {self.world_frame}. '
            f'Valid measurements must be <= {self.max_age:.2f} s old.')
        self.get_logger().info(
            'This node publishes pose estimates only, NEVER /cmd_vel.')

    def _warn_throttled(self, message):
        now = time.monotonic()
        if now - self._last_warning_log > 4.0:
            self.get_logger().warn(message)
            self._last_warning_log = now

    def _set_valid(self, value):
        self.valid_pub.publish(Bool(data=bool(value)))
        if self._was_valid and not value:
            self.get_logger().warn('Vision pose invalid: tag missing or measurement stale.')
        self._was_valid = value

    def update_pose(self):
        try:
            # TF target <- source, so this is exactly ^C T_M.
            tf = self.tf_buffer.lookup_transform(
                self.camera_frame, self.tag_frame, Time())
        except TransformException as exc:
            self._set_valid(False)
            self._warn_throttled(f'Waiting for camera-to-tag TF: {exc}')
            return

        stamp_ns = tf.header.stamp.sec * 1_000_000_000 + tf.header.stamp.nanosec
        now_ns = self.get_clock().now().nanoseconds
        age = (now_ns - stamp_ns) / 1e9
        if stamp_ns == 0 or age > self.max_age or age < -0.5:
            self._set_valid(False)
            self._warn_throttled(
                f'Skipping stale/invalid tag TF: age={age:.3f} sec. '
                'Check that the tag is visible and clocks are synchronized.')
            return

        self._set_valid(True)
        # Do not republish an old observation as a new camera measurement.
        if stamp_ns == self._last_stamp_ns:
            return
        self._last_stamp_ns = stamp_ns

        tr = tf.transform.translation
        q = tf.transform.rotation
        try:
            T_C_M = make_transform(
                [tr.x, tr.y, tr.z], [q.x, q.y, q.z, q.w])
            # Lab 5 formula: ^O T_R = ^O T_M (^C T_M)^-1 (^R T_C)^-1
            T_O_R = self.T_O_M @ inverse_transform(T_C_M) @ self.T_C_R
            out_q = matrix_to_quaternion(T_O_R)
        except (ValueError, ArithmeticError) as exc:
            self._set_valid(False)
            self._warn_throttled(f'Invalid transform: {exc}')
            return

        pos = T_O_R[:3, 3]
        yaw = math.atan2(T_O_R[1, 0], T_O_R[0, 0])

        pose = PoseStamped()
        pose.header.frame_id = self.world_frame
        pose.header.stamp = tf.header.stamp   # preserve AprilTag acquisition time
        pose.pose.position.x = float(pos[0])
        pose.pose.position.y = float(pos[1])
        pose.pose.position.z = float(pos[2])
        pose.pose.orientation.x = float(out_q[0])
        pose.pose.orientation.y = float(out_q[1])
        pose.pose.orientation.z = float(out_q[2])
        pose.pose.orientation.w = float(out_q[3])
        self.pose_pub.publish(pose)

        flat = Float64MultiArray()
        flat.layout.dim = [
            MultiArrayDimension(label='rows', size=4, stride=16),
            MultiArrayDimension(label='columns', size=4, stride=4),
        ]
        flat.data = T_O_R.reshape(16).tolist()  # row-major, 16 values
        self.matrix_pub.publish(flat)

        # Optional visualization frame: DO NOT use 'base_link' as the child.
        # base_link already belongs to base_link -> camera -> tag TF chain.
        if self.tf_broadcaster is not None:
            estimate_tf = TransformStamped()
            estimate_tf.header = pose.header
            estimate_tf.child_frame_id = self.estimated_robot_frame
            estimate_tf.transform.translation.x = float(pos[0])
            estimate_tf.transform.translation.y = float(pos[1])
            estimate_tf.transform.translation.z = float(pos[2])
            estimate_tf.transform.rotation = pose.pose.orientation
            self.tf_broadcaster.sendTransform(estimate_tf)

        now_wall = time.monotonic()
        if now_wall - self._last_info_log >= 1.0:
            self.get_logger().info(
                f'O_T_R pose: x={pos[0]:+.3f} m, y={pos[1]:+.3f} m, '
                f'z={pos[2]:+.3f} m, yaw={math.degrees(yaw):+.2f} deg, '
                f'tag_age={age:.3f} s')
            self.get_logger().info(
                'O_T_R =\n' + np.array2string(T_O_R, precision=4,
                                            suppress_small=True))
            self._last_info_log = now_wall


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VisionPoseEstimator()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
