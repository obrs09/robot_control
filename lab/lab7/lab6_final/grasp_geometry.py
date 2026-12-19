"""Geometry for a top-down reach, grasp, and deposit in the Lite 6 base frame."""

from dataclasses import dataclass
import json
import warnings

import numpy as np
from scipy.spatial.transform import Rotation


def vector(values, size, label):
    array = np.asarray(values, dtype=float)
    if array.shape != (size,) or not np.isfinite(array).all():
        raise ValueError(f'{label} must contain {size} finite numbers.')
    return array


def vector_arg(text, size, label):
    try:
        return vector(json.loads(text), size, label)
    except (TypeError, ValueError) as error:
        raise ValueError(f'Provide {label} as a quoted numeric list of length {size}.') from error


def quaternion_rotation(values):
    q = vector(values, 4, 'Quaternion xyzw')
    if not np.isclose(np.linalg.norm(q), 1.0, atol=0.01, rtol=0):
        raise ValueError('Quaternion must be approximately unit length in [x,y,z,w] order.')
    return Rotation.from_quat(q)


@dataclass(frozen=True)
class TagToBase:
    translation_m: np.ndarray
    rotation: Rotation

    def point(self, xyz_tag):
        return self.rotation.apply(xyz_tag) + self.translation_m


def base_pose(point, orientation, frame, base_frame, tag_frame, transform):
    if frame == base_frame:
        return point, orientation
    if frame != tag_frame:
        raise ValueError(f'Unsupported frame {frame!r}. Use {tag_frame!r} or {base_frame!r}.')
    if transform is None:
        raise ValueError('Set base_from_tag_xyz_m and base_from_tag_quat_xyzw for AprilTag input.')
    return transform.point(point), None if orientation is None else transform.rotation * orientation


def tool_orientation(taught_rpy, cube_orientation, align_cube_yaw):
    taught = Rotation.from_euler('xyz', taught_rpy)
    if not align_cube_yaw:
        return taught
    if cube_orientation is None:
        raise ValueError('Cube yaw alignment requires a manual cube pose with a measured quaternion.')
    heading = cube_orientation.apply([1.0, 0.0, 0.0])
    if np.linalg.norm(heading[:2]) < 1e-6:
        raise ValueError('The cube x-axis has no usable heading in the base XY plane.')
    # Rotate the taught tool about base Z by the cube heading, preserving its downward axis.
    return Rotation.from_euler('z', np.arctan2(heading[1], heading[0])) * taught


@dataclass(frozen=True)
class Pose:
    xyz: np.ndarray
    rpy: np.ndarray

    @classmethod
    def from_rotation(cls, xyz, rotation):
        with warnings.catch_warnings():
            warnings.filterwarnings('ignore', message='Gimbal lock detected', category=UserWarning)
            return cls(np.asarray(xyz, dtype=float), rotation.as_euler('xyz'))

    @property
    def quat(self):
        return Rotation.from_euler('xyz', self.rpy).as_quat()

    def errors(self, other):
        translation = np.linalg.norm(self.xyz - other.xyz)
        relative = Rotation.from_euler('xyz', self.rpy).inv() * Rotation.from_euler('xyz', other.rpy)
        return float(translation), float(relative.magnitude())

    def as_dict(self):
        return {'xyz_m': self.xyz.tolist(), 'rpy_rad': self.rpy.tolist(), 'quat_xyzw': self.quat.tolist()}


@dataclass(frozen=True)
class Step:
    stage: str
    name: str
    target: Pose = None
    gripper: str = None


def waypoints(cube, place, tcp_z_offset, travel_z, orientation, current=None, bounds=None,
              approach_dz=0.05, release_dz=0.01, close_at_end=False):
    # LAB6-FINAL (suction cup): descend onto cube, suction ON, lift to travel_z, hold,
    # move over place point, lower, suction OFF, retreat. No suction command before the pick.
    pick = cube + np.array([0.0, 0.0, tcp_z_offset])
    drop = place + np.array([0.0, 0.0, tcp_z_offset + release_dz])
    if travel_z <= max(pick[2], drop[2]) + approach_dz:
        raise ValueError('travel_z_m must be above the approach heights (grasp/release + approach_dz_m).')
    level = max(travel_z, current.xyz[2]) if current is not None else travel_z
    up = np.array([0.0, 0.0, approach_dz])
    above_pick = np.array([pick[0], pick[1], level])
    above_drop = np.array([drop[0], drop[1], level])
    steps = []
    if current is not None and current.xyz[2] < level:
        lifted_start = Pose(np.array([current.xyz[0], current.xyz[1], level]), current.rpy)
        steps.append(Step('approaching', 'raise_at_start', lifted_start))

    steps.extend([
        Step('approaching', 'above_cube', Pose.from_rotation(above_pick, orientation)),
        Step('approaching', 'near_cube', Pose.from_rotation(pick + up, orientation)),
        Step('approaching', 'descend_to_cube', Pose.from_rotation(pick, orientation)),
        Step('grasping', 'close_on_cube', gripper='close'),
        Step('grasping', 'lift_cube', Pose.from_rotation(above_pick, orientation)),
        Step('grasping', 'hold_lifted', gripper='hold'),
        Step('placing', 'transfer_above_place', Pose.from_rotation(above_drop, orientation)),
        Step('placing', 'near_place', Pose.from_rotation(drop + up, orientation)),
        Step('placing', 'at_release', Pose.from_rotation(drop, orientation)),
        Step('placing', 'release_cube', gripper='open'),
        Step('placing', 'retreat', Pose.from_rotation(above_drop, orientation)),
    ])
    if close_at_end:
        steps.append(Step('placing', 'close_gripper_end', gripper='close'))
    if bounds is not None:
        low, high = bounds
        targets = [(step.name, step.target.xyz) for step in steps if step.target is not None]
        if current is not None:
            targets.insert(0, ('current_tcp', current.xyz))
        for name, xyz in targets:
            if np.any(xyz < low) or np.any(xyz > high):
                raise ValueError(f'{name} is outside the configured TCP workspace: {xyz.tolist()} m.')
    return steps
