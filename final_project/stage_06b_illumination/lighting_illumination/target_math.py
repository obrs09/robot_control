"""Tag-plane illumination geometry and measurement freshness, without ROS."""
from dataclasses import dataclass
import math

import numpy as np


def validate_offsets(right_m, up_m):
    """Return finite metre offsets, bounded to the small stage-6B target area."""
    if any(isinstance(v, (bool, str)) for v in (right_m, up_m)):
        raise ValueError('offsets must be finite numbers')
    try:
        right, up = float(right_m), float(up_m)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError('offsets must be finite numbers') from exc
    if not all(math.isfinite(v) for v in (right, up)):
        raise ValueError('offsets must be finite numbers')
    if max(abs(right), abs(up)) > .25 + 1e-12:
        raise ValueError('each offset must be within [-0.25, 0.25] m')
    if math.hypot(right, up) > .30 + 1e-12:
        raise ValueError('combined offset must not exceed 0.30 m')
    return right, up


def plane_axes(outward_normal):
    """Semantic upright axes, independent of the tag's printed-axis rotation.

    Project base +Z into the observed plane. Looking at the default -X-facing
    target, positive right is -Y and positive up is +Z. Nearly horizontal
    target planes are rejected because this upright convention is ambiguous.
    """
    normal = np.asarray(outward_normal, dtype=float)
    if normal.shape != (3,) or not np.all(np.isfinite(normal)):
        raise ValueError('invalid plane normal')
    length = np.linalg.norm(normal)
    if length < 1e-9:
        raise ValueError('invalid plane normal')
    normal = normal / length
    up = np.array([0., 0., 1.]) - normal[2] * normal
    length = np.linalg.norm(up)
    if length < 1e-4:
        raise ValueError('target plane has no stable upright direction')
    up /= length
    right = np.cross(up, normal)
    return right, up, normal


def illumination_point(center, outward_normal, right_m, up_m):
    """Return point, semantic right, semantic up, and unit outward normal."""
    right_m, up_m = validate_offsets(right_m, up_m)
    center = np.asarray(center, dtype=float)
    if center.shape != (3,) or not np.all(np.isfinite(center)):
        raise ValueError('invalid target center')
    right, up, normal = plane_axes(outward_normal)
    return center + right_m * right + up_m * up, right, up, normal


@dataclass
class FreshSample:
    """A repeated header cannot extend the lifetime of a measurement."""
    timeout: float = .4
    stamp_ns: int = -1
    received_wall: float = -1.

    def accept(self, stamp_ns, ros_now_ns, wall_now):
        if stamp_ns <= self.stamp_ns:
            return False, 'duplicate_or_out_of_order_stamp'
        age = (ros_now_ns - stamp_ns) / 1e9
        if age < -.1:
            return False, 'future_header'
        if age > self.timeout:
            return False, 'stale_header'
        self.stamp_ns, self.received_wall = int(stamp_ns), float(wall_now)
        return True, ''

    def reason(self, ros_now_ns, wall_now):
        if self.stamp_ns < 0:
            return 'missing_sample'
        age = (ros_now_ns - self.stamp_ns) / 1e9
        if age < -.1:
            return 'future_header'
        if age > self.timeout:
            return 'stale_header'
        if wall_now - self.received_wall > self.timeout:
            return 'stale_receipt'
        return ''


def stationary_twist(linear, angular, threshold=.01):
    """Require finite, small full-vector measured speeds, not commanded speed."""
    linear, angular = np.asarray(linear, dtype=float), np.asarray(angular, dtype=float)
    if linear.shape != (3,) or angular.shape != (3,):
        return False
    return bool(np.all(np.isfinite(linear)) and np.all(np.isfinite(angular))
                and np.linalg.norm(linear) < threshold
                and np.linalg.norm(angular) < threshold)
