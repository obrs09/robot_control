#!/usr/bin/env python3
"""Lab 2: direct *world-frame* 3D reconstruction from two monocular calibrations.

AprilTag ID 1 is fixed to the table and defines the world coordinate frame.
The left and right cameras each detect that SAME physical tag. Two apriltag_ros
nodes publish camera->tag_left and camera_right->tag_right respectively. The
TF child frame names differ to avoid the same child having two TF parents; their
physical origins/axes are the same AprilTag world frame.

NO cv2.triangulatePoints, stereo YAML, or intermediate camera-frame XYZ is used.
The world XYZ is solved directly from camera-to-world extrinsics and the two
undistorted pixel observations. The two-view equations are still triangulation
in the mathematical sense.
"""

import os
from pathlib import Path

import cv2
import message_filters
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformException, TransformListener
from lab6_pick_place.msg import CubeDetection

DESKTOP = Path.home() / 'Desktop'
# LEFT_MONO_YAML = DESKTOP / 'calibration/left/ost_left.yaml'
# RIGHT_MONO_YAML = DESKTOP / 'calibration/right/ost_right.yaml'
LEFT_MONO_YAML = DESKTOP / 'student/src/my_package/calibrationdata/ost_left.yaml'
RIGHT_MONO_YAML = DESKTOP / 'student/src/my_package/calibrationdata/ost_right.yaml'
print(LEFT_MONO_YAML)
LEFT_TAG_FRAME = 'tag_left'
RIGHT_TAG_FRAME = 'tag_right'
TAG_ID = 1


def load_individual_calibration(path):
    """Load a ROS camera_calibration YAML; no calibration is performed here."""
    with open(path, 'r', encoding='utf-8') as stream:
        data = yaml.safe_load(stream)

    K = np.asarray(data['camera_matrix']['data'], dtype=float).reshape(3, 3)
    D = np.asarray(data['distortion_coefficients']['data'], dtype=float).reshape(-1)
    R = np.asarray(data['rectification_matrix']['data'], dtype=float).reshape(3, 3)
    P = np.asarray(data['projection_matrix']['data'], dtype=float).reshape(3, 4)

    if not (np.all(np.isfinite(K)) and np.all(np.isfinite(D))
            and np.all(np.isfinite(R)) and np.all(np.isfinite(P))):
        raise ValueError(f'Nonfinite camera calibration: {path}')
    if abs(np.linalg.det(K)) < 1e-12 or abs(np.linalg.det(R)) < 1e-12:
        raise ValueError(f'Invalid intrinsic/rectification matrix: {path}')
    if not np.allclose(P[:, 3], 0.0, atol=1e-8):
        raise ValueError(
            f'{path} has a nonzero projection translation. '
            'Use the INDIVIDUAL (mono) camera calibration, not stereo YAML.'
        )
    return K, D, R, P


def transform_to_matrix(tf_msg):
    """Convert geometry_msgs/TransformStamped into H_target_from_source."""
    t = tf_msg.transform.translation
    q = tf_msg.transform.rotation
    qv = np.array([q.x, q.y, q.z, q.w], dtype=float)
    length = np.linalg.norm(qv)
    if not np.isfinite(length) or length < 1e-12:
        raise ValueError('Invalid quaternion in AprilTag TF')
    x, y, z, w = qv / length

    rotation = np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ], dtype=float)
    H = np.eye(4, dtype=float)
    H[:3, :3] = rotation
    H[:3, 3] = [t.x, t.y, t.z]
    return H


def undistort_to_normalized(uv, K, D, R):
    """Convert raw pixel (u,v) to normalized *rectified* camera ray (x,y).

    This is a 2D lens-distortion correction, NOT 3D triangulation.
    The rectified image used by AprilTag pose estimation has the same R axes.
    """
    points = np.asarray(uv, dtype=float).reshape(1, 1, 2)
    xy = cv2.undistortPoints(points, K, D, R=R).reshape(2)
    return xy


def manual_world_xyz(xy_left, xy_right, H_left_from_world, H_right_from_world):
    """Solve four pinhole equations *directly for* [Xw, Yw, Zw].

    Given Xcamera = Rcamera_from_world @ Xworld + tcamera_from_world,
      x = (r1.Xworld + tx) / (r3.Xworld + tz)
      y = (r2.Xworld + ty) / (r3.Xworld + tz)
    Rearrange into A @ Xworld = b for both cameras, then normal equations.
    """
    rows = []
    rhs = []
    for (x, y), H in ((xy_left, H_left_from_world),
                      (xy_right, H_right_from_world)):
        r1, r2, r3 = H[:3, :3]
        tx, ty, tz = H[:3, 3]
        rows.extend((r1 - x*r3, r2 - y*r3))
        rhs.extend((x*tz - tx, y*tz - ty))

    A = np.asarray(rows, dtype=float)
    b = np.asarray(rhs, dtype=float)
    if not np.all(np.isfinite(A)) or not np.all(np.isfinite(b)):
        return None
    if np.linalg.cond(A) > 1e6:  # insufficient baseline / near-parallel rays
        return None
    try:
        world_xyz = np.linalg.solve(A.T @ A, A.T @ b)
    except np.linalg.LinAlgError:
        return None
    if not np.all(np.isfinite(world_xyz)):
        return None

    # Valid objects must lie in front of BOTH camera optical centers.
    for H in (H_left_from_world, H_right_from_world):
        camera_xyz = H[:3, :3] @ world_xyz + H[:3, 3]
        if camera_xyz[2] <= 0.0:
            return None
    return world_xyz


def rectified_reprojection_error(world_xyz, uv_raw, K, D, R, P,
                                 H_camera_from_world):
    """Compare reconstructed projection with rectified (u,v), in pixels."""
    point_rect = cv2.undistortPoints(
        np.asarray(uv_raw, dtype=float).reshape(1, 1, 2), K, D,
        R=R, P=P[:, :3]
    ).reshape(2)
    xyz_cam = H_camera_from_world[:3, :3] @ world_xyz + H_camera_from_world[:3, 3]
    pixel_h = P[:, :3] @ xyz_cam
    if abs(pixel_h[2]) < 1e-12:
        return float('nan')
    point_pred = pixel_h[:2] / pixel_h[2]
    return float(np.linalg.norm(point_rect - point_pred))


class StereoCubeDetector(Node):
    def __init__(self):
        super().__init__('stereo_cube_world_manual')
        self.bridge = CvBridge()

        self.declare_parameter('left_calibration_file', str(LEFT_MONO_YAML))
        self.declare_parameter('right_calibration_file', str(RIGHT_MONO_YAML))
        self.declare_parameter('left_tag_frame', LEFT_TAG_FRAME)
        self.declare_parameter('right_tag_frame', RIGHT_TAG_FRAME)
        self.declare_parameter('cube_detection_topic', '/stereo/cube_detection')
        self.declare_parameter('show_windows', True)
        # LAB6-PUB: maximum reprojection error (px) for a detection to be sent to the arm
        self.declare_parameter('max_reprojection_px', 3.0)
        self.max_reprojection_px = float(self.get_parameter('max_reprojection_px').value)

        left_yaml = Path(self.get_parameter('left_calibration_file').value).expanduser()
        right_yaml = Path(self.get_parameter('right_calibration_file').value).expanduser()
        print('left_yaml=',left_yaml)
        self.left_tag_frame = str(self.get_parameter('left_tag_frame').value)
        self.right_tag_frame = str(self.get_parameter('right_tag_frame').value)
        
        self.cube_pub = self.create_publisher(
            CubeDetection, self.get_parameter('cube_detection_topic').value, 10
        )

        self.KL, self.DL, self.RL, self.PL = load_individual_calibration(left_yaml)
        self.KR, self.DR, self.RR, self.PR = load_individual_calibration(right_yaml)
        self.get_logger().info(f'Left MONO calibration:  {left_yaml}')
        self.get_logger().info(f'Right MONO calibration: {right_yaml}')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # These are H_camera_from_world (tag), not H_world_from_camera.
        self.H_left_from_world = None
        self.H_right_from_world = None
        self.seen_left_tf = False
        self.seen_right_tf = False
        self.frame_count = 0

        display_available = bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))
        self.show_windows = bool(self.get_parameter('show_windows').value) and display_available
        if not self.show_windows:
            self.get_logger().warn('OpenCV display disabled; world XYZ still prints to the terminal.')

        self.left_sub = message_filters.Subscriber(
            self, Image, '/stereo/left/image_raw', qos_profile=qos_profile_sensor_data
        )
        self.right_sub = message_filters.Subscriber(
            self, Image, '/stereo/right/image_raw', qos_profile=qos_profile_sensor_data
        )
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.left_sub, self.right_sub], queue_size=10, slop=0.10
        )
        self.sync.registerCallback(self.stereo_callback)
        self.get_logger().info('Waiting for two camera images and both AprilTag TF poses')

    def detect_cube(self, image):
        """Retained original pipeline: threshold, components, Canny and Hough."""
        output = image.copy()
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 0)
        _, mask = cv2.threshold(gray, 80, 255, cv2.THRESH_BINARY_INV)
        mask = cv2.morphologyEx(
            mask, cv2.MORPH_OPEN, np.ones((3, 3), dtype=np.uint8)
        )
        mask = cv2.morphologyEx(
            mask, cv2.MORPH_CLOSE, np.ones((5, 5), dtype=np.uint8)
        )

        n, labels, stats, centroids = cv2.connectedComponentsWithStats(
            mask, connectivity=8
        )
        height, width = gray.shape
        best, best_score = -1, 0.0
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if not 500 <= area <= 50000:
                continue
            if x <= 2 or y <= 2 or x + w >= width - 2 or y + h >= height - 2:
                continue
            fill = area / float(w * h)
            aspect = max(w, h) / float(max(1, min(w, h)))
            if fill < 0.35 or aspect > 4.0:
                continue
            score = area * fill
            if score > best_score:
                best, best_score = i, score

        if best == -1:
            cv2.putText(output, 'Cube not detected', (20, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            return None, output, mask

        x, y, w, h, _ = stats[best]
        u, v = centroids[best]
        chosen_mask = np.zeros_like(mask)
        chosen_mask[labels == best] = 255
        edges = cv2.Canny(chosen_mask, 50, 150)
        lines = cv2.HoughLinesP(edges, 1, np.pi/180, 20,
                                minLineLength=15, maxLineGap=8)
        if lines is not None:
            for x1, y1, x2, y2 in lines[:, 0]:
                cv2.line(output, (x1, y1), (x2, y2), (255, 0, 0), 2)
        cv2.rectangle(output, (x, y), (x+w, y+h), (0, 255, 0), 2)
        cv2.circle(output, (round(u), round(v)), 6, (0, 0, 255), -1)
        cv2.putText(output, f'raw uv=({u:.1f}, {v:.1f})',
                    (min(round(u)+10, width-230), round(v)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
        return (float(u), float(v)), output, mask

    def update_camera_tag_pose(self, camera_frame, tag_frame, is_left):
        """Read TF camera <- tag. Tag axes ARE the world axes."""
        if not camera_frame:
            return
        try:
            tf = self.tf_buffer.lookup_transform(camera_frame, tag_frame, Time())
            H = transform_to_matrix(tf)
            if is_left:
                self.H_left_from_world = H
                if not self.seen_left_tf:
                    self.get_logger().info(
                        f'Left TF ready: {camera_frame} <- {tag_frame} (world)'
                    )
                    self.seen_left_tf = True
            else:
                self.H_right_from_world = H
                if not self.seen_right_tf:
                    self.get_logger().info(
                        f'Right TF ready: {camera_frame} <- {tag_frame} (world)'
                    )
                    self.seen_right_tf = True
        except (TransformException, ValueError) as error:
            # Cache last valid pose: valid while tag/table AND cameras remain fixed.
            cached = self.H_left_from_world if is_left else self.H_right_from_world
            if cached is None and self.frame_count % 60 == 0:
                side = 'left' if is_left else 'right'
                self.get_logger().warn(f'Waiting for {side} AprilTag TF: {error}')

    @staticmethod
    def write_text(image, line, y, color):
        cv2.putText(image, line, (20, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.53, color, 2)
                    
    def publish_cube(self, stamp, world, left_pixel, right_pixel, errors):
        if not all(np.isfinite(e) and e <= self.max_reprojection_px for e in errors):
            return
        detection = CubeDetection()
        detection.header.stamp = stamp
        detection.header.frame_id = self.left_tag_frame
        detection.position.x, detection.position.y, detection.position.z = map(float, world)
        detection.left_pixel = list(map(float, left_pixel))
        detection.right_pixel = list(map(float, right_pixel))
        detection.reprojection_error_px = list(map(float, errors))
        self.cube_pub.publish(detection)

    def stereo_callback(self, left_msg, right_msg):
        try:
            left = self.bridge.imgmsg_to_cv2(left_msg, desired_encoding='bgr8')
            right = self.bridge.imgmsg_to_cv2(right_msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(f'cv_bridge: {exc}')
            return

        self.frame_count += 1
        self.update_camera_tag_pose(
            left_msg.header.frame_id, self.left_tag_frame, is_left=True
        )
        self.update_camera_tag_pose(
            right_msg.header.frame_id, self.right_tag_frame, is_left=False
        )

        left_raw, left_output, left_mask = self.detect_cube(left)
        right_raw, right_output, right_mask = self.detect_cube(right)

        if left_raw is not None and right_raw is not None:

            if self.H_left_from_world is None or self.H_right_from_world is None:
                self.write_text(left_output, 'Waiting for BOTH camera AprilTag poses',
                                70, (0, 0, 255))
            else:
                left_xy = undistort_to_normalized(left_raw, self.KL, self.DL, self.RL)
                right_xy = undistort_to_normalized(right_raw, self.KR, self.DR, self.RR)
                world = manual_world_xyz(
                    left_xy, right_xy,
                    self.H_left_from_world, self.H_right_from_world
                )
                self.write_text(
                    left_output, f'L normalized xy=({left_xy[0]:.3f}, {left_xy[1]:.3f})',
                    70, (0, 255, 255)
                )
                self.write_text(
                    right_output, f'R normalized xy=({right_xy[0]:.3f}, {right_xy[1]:.3f})',
                    70, (0, 255, 255)
                )
                if world is None:
                    self.write_text(left_output, 'World XYZ unreliable: check TF/baseline',
                                    100, (0, 0, 255))
                else:
                    err_left = rectified_reprojection_error(
                        world, left_raw, self.KL, self.DL, self.RL, self.PL,
                        self.H_left_from_world
                    )
                    err_right = rectified_reprojection_error(
                        world, right_raw, self.KR, self.DR, self.RR, self.PR,
                        self.H_right_from_world
                    )
                    self.write_text(
                        left_output,
                        f'World XYZ=({world[0]:.3f}, {world[1]:.3f}, {world[2]:.3f}) m',
                        100, (0, 255, 0)
                    )
                    self.write_text(
                        left_output,
                        f'Reprojection L={err_left:.2f}px R={err_right:.2f}px',
                        130, (0, 255, 0)
                    )
                    # LAB6-PUB: send the cube position (AprilTag frame) to the pick-and-place action
                    self.publish_cube(left_msg.header.stamp, world, left_raw, right_raw,
                                      (err_left, err_right))
                    if self.frame_count % 10 == 0:
                        self.get_logger().info(
                            f'Raw L={np.round(left_raw, 2)}, '
                            f'Raw R={np.round(right_raw, 2)} | '
                            f'World XYZ={np.round(world, 4)} m | '
                            f'reproj L={err_left:.2f}px R={err_right:.2f}px'
                        )

        if self.show_windows:
            cv2.imshow('LEFT - Cube Detection / World XYZ', left_output)
            cv2.imshow('RIGHT - Cube Detection', right_output)
            cv2.imshow('LEFT - Mask', left_mask)
            cv2.imshow('RIGHT - Mask', right_mask)
            cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = StereoCubeDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()