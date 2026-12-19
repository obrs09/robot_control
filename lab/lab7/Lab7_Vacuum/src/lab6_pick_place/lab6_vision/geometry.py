"""Calibrated two-view geometry from the Lab 6 detector."""
import cv2
import numpy as np
import yaml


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
