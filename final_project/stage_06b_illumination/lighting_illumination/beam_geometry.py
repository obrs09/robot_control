"""Geometric light-ray and cone intersections; no radiometric or shadow model."""
from dataclasses import dataclass
import math
import numpy as np


def vector(value):
    result = np.asarray(value, dtype=float)
    if result.shape != (3,) or not np.all(np.isfinite(result)):
        raise ValueError('nonfinite_geometry')
    return result


def unit(value):
    result = vector(value)
    length = float(np.linalg.norm(result))
    if length < 1e-9:
        raise ValueError('degenerate_direction')
    return result / length


def ray_plane(origin, axis, center, normal, max_distance=10., front_only=True):
    """Return hit and ray distance, rejecting backward, grazing and distant hits."""
    origin, center, axis, normal = vector(origin), vector(center), unit(axis), unit(normal)
    if not math.isfinite(max_distance) or max_distance <= 0.:
        raise ValueError('invalid_max_distance')
    denominator = float(np.dot(axis, normal))
    side = float(np.dot(origin - center, normal))
    if abs(denominator) < 1e-7:
        raise ValueError('ray_parallel_to_plane')
    if front_only and (side <= 1e-6 or denominator >= 0.):
        raise ValueError('plane_back_face')
    distance = -side / denominator
    if distance <= 1e-6:
        raise ValueError('plane_behind_light')
    if distance > max_distance:
        raise ValueError('intersection_out_of_range')
    return origin + distance * axis, distance


def cone_footprint(origin, axis, center, normal, half_angle_deg=5., samples=48,
                   max_distance=10.):
    """Sample cone boundary on the target plane; missing edges remain None."""
    axis = unit(axis)
    if not math.isfinite(half_angle_deg) or not 0.1 <= half_angle_deg <= 30.:
        raise ValueError('invalid_half_angle')
    if not isinstance(samples, int) or not 12 <= samples <= 256:
        raise ValueError('invalid_ring_samples')
    seed = np.array([0., 0., 1.]) if abs(axis[2]) < .9 else np.array([0., 1., 0.])
    horizontal = unit(np.cross(axis, seed))
    vertical = np.cross(axis, horizontal)
    spread = math.tan(math.radians(half_angle_deg))
    ring = []
    for theta in np.linspace(0., 2. * math.pi, samples, endpoint=False):
        direction = unit(axis + spread * (math.cos(theta) * horizontal + math.sin(theta) * vertical))
        try:
            hit, _ = ray_plane(origin, direction, center, normal, max_distance)
            ring.append(hit)
        except ValueError:
            ring.append(None)
    return ring


@dataclass
class BeamSolution:
    origin: np.ndarray
    axis: np.ndarray
    hit: np.ndarray
    desired: np.ndarray
    center: np.ndarray
    normal: np.ndarray
    distance: float
    position_error: float
    pointing_error: float
    ring: list


def solve_beam(origin, axis, center, normal, desired, half_angle_deg=5., samples=48,
               max_distance=10.):
    origin, axis, center, normal, desired = (vector(origin), unit(axis), vector(center),
                                             unit(normal), vector(desired))
    if abs(float(np.dot(desired - center, normal))) > .005:
        raise ValueError('desired_point_off_plane')
    hit, distance = ray_plane(origin, axis, center, normal, max_distance)
    direction = unit(desired - origin)
    angular_error = math.acos(float(np.clip(np.dot(axis, direction), -1., 1.)))
    ring = cone_footprint(origin, axis, center, normal, half_angle_deg, samples, max_distance)
    return BeamSolution(origin, axis, hit, desired, center, normal, distance,
                        float(np.linalg.norm(hit - desired)), angular_error, ring)
