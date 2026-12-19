"""Analytical look-at geometry for the existing vertical pan / -Y tilt mount."""
from dataclasses import dataclass
import math
import numpy as np


@dataclass
class AimSolution:
    pan: float
    tilt: float
    limited: bool


def look_at(target, pivot, pan_limits, tilt_limits, min_distance=.35):
    delta = np.asarray(target, dtype=float) - np.asarray(pivot, dtype=float)
    if delta.shape != (3,) or not np.all(np.isfinite(delta)):
        raise ValueError('nonfinite_target')
    if np.linalg.norm(delta) < min_distance:
        raise ValueError('target_too_close')
    planar = float(np.hypot(delta[0], delta[1]))
    if planar < .001:
        raise ValueError('pan_singularity')
    pan = math.atan2(delta[1], delta[0])
    tilt = math.atan2(delta[2], planar)
    bounded_pan = float(np.clip(pan, *pan_limits))
    bounded_tilt = float(np.clip(tilt, *tilt_limits))
    return AimSolution(bounded_pan, bounded_tilt,
                       abs(bounded_pan-pan) > 1e-8 or abs(bounded_tilt-tilt) > 1e-8)


def pointing_error(light_transform, target):
    direction = np.asarray(light_transform)[:3, 0]
    delta = np.asarray(target) - np.asarray(light_transform)[:3, 3]
    distance = float(np.linalg.norm(delta))
    if distance < .001 or not np.all(np.isfinite(delta)):
        raise ValueError('target_too_close')
    return math.acos(float(np.clip(np.dot(direction, delta)/distance, -1., 1.)))


def move_point(transform, point):
    return np.asarray(transform)[:3, :3] @ np.asarray(point) + np.asarray(transform)[:3, 3]

