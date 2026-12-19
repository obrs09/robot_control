"""Standard D-H forward kinematics for the nominal UFACTORY Lite 6 flange."""

import warnings

import numpy as np
from scipy.spatial.transform import Rotation


# Standard D-H rows: joint zero offset (deg), d (m), alpha (deg), a (m).
DH_ROWS = (
    (0, 0.2433, -90, 0.0),
    (-90, 0.0, 180, 0.2000),
    (-90, 0.0, 90, 0.0870),
    (0, 0.2276, 90, 0.0),
    (0, 0.0, -90, 0.0),
    (0, 0.0615, 0, 0.0),
)


def finite_vector(values, length, label):
    vector = np.asarray(values, dtype=float)
    if vector.shape != (length,) or not np.all(np.isfinite(vector)):
        raise ValueError(f'{label} must contain {length} finite numbers.')
    return vector


def standard_dh_matrix(theta, d, alpha, a):
    """One transform: Rz(theta) Tz(d) Tx(a) Rx(alpha). Angles are radians."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0, sa, ca, d],
        [0, 0, 0, 1],
    ])


def forward_kinematics(joint_angles):
    """Return ^base T_flange for six unshifted joint angles in degrees."""
    joint_angles = finite_vector(joint_angles, 6, 'Joint angles (rad)')
    # print(joint_angles)
    transform = np.eye(4)
    for q, (offset, d, alpha, a) in zip(joint_angles, DH_ROWS):
        transform = transform @ standard_dh_matrix(np.deg2rad(q) + np.deg2rad(offset), d, np.deg2rad(alpha), a)
    return transform


def roll_pitch_yaw(rotation):
    """Fixed-axis XYZ angles. At gimbal lock SciPy chooses yaw = 0."""
    with warnings.catch_warnings():
        warnings.filterwarnings('ignore', message='Gimbal lock detected', category=UserWarning)
        return rotation.as_euler('xyz',degrees=True)


def pose_values(transform):
    orientation = Rotation.from_matrix(transform[:3, :3])
    return transform[:3, 3], roll_pitch_yaw(orientation)
