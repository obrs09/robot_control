"""2-D swept-disc clearance for the existing differential-drive base."""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class Settings:
    radius: float = .34
    stand_off: float = .15
    slow_band: float = .55
    reaction_time: float = .35
    brake_acceleration: float = .5
    horizon: float = 1.2
    step: float = .015


def scan_points(scan):
    values = (scan.angle_min, scan.angle_max, scan.angle_increment, scan.range_min, scan.range_max)
    if not all(math.isfinite(v) for v in values):
        raise ValueError('invalid_scan_metadata')
    count = len(scan.ranges)
    if count < 360 or scan.angle_increment <= 0 or scan.angle_max-scan.angle_min < 2*math.pi-.03:
        raise ValueError('incomplete_scan_coverage')
    if abs(scan.angle_min+(count-1)*scan.angle_increment-scan.angle_max) > .02:
        raise ValueError('inconsistent_scan_angles')
    if not 0 < scan.range_min <= .15 or scan.range_max < 2.:
        raise ValueError('unsupported_scan_range')
    ranges = np.asarray(scan.ranges, dtype=float)
    # +inf means no return within range. NaN, -inf and impossible ranges are
    # unknown measurements, never evidence of free space.
    valid = np.isposinf(ranges) | (np.isfinite(ranges) & (ranges >= scan.range_min-.001) & (ranges <= scan.range_max+.001))
    if not np.all(valid):
        raise ValueError('invalid_scan_ranges')
    finite = np.isfinite(ranges)
    angles = scan.angle_min+np.arange(count)*scan.angle_increment
    return np.column_stack((ranges[finite]*np.cos(angles[finite]),
                            ranges[finite]*np.sin(angles[finite]), np.zeros(np.count_nonzero(finite))))


def swept_clearance(points, linear, angular, cfg=Settings()):
    """Travel until a conservative circular footprint touches a measured point.

    The sweep follows signed curvature, covering forward/reverse and turns.
    Sampling subtracts one spatial step so it never overstates clearance.
    """
    if len(points) == 0:
        return cfg.horizon
    xy = np.asarray(points)[:, :2]
    if abs(linear) < .01:
        return max(0., float(np.min(np.linalg.norm(xy, axis=1)))-cfg.radius)
    distance = np.arange(0., cfg.horizon+cfg.step, cfg.step)
    signed = math.copysign(1., linear)*distance
    curvature = angular/linear
    if abs(curvature) < 1e-6:
        path = np.column_stack((signed, np.zeros_like(signed)))
    else:
        path = np.column_stack((np.sin(curvature*signed)/curvature,
                                (1.-np.cos(curvature*signed))/curvature))
    squared = np.sum((xy[:, None, :]-path[None, :, :])**2, axis=2)
    # Include discretization inflation to catch points between sampled centres.
    hits = np.flatnonzero(np.any(squared <= (cfg.radius+cfg.step)**2, axis=0))
    return max(0., float(distance[hits[0]])-cfg.step) if len(hits) else cfg.horizon


def evaluate(points, command, measured=(0., 0.), cfg=Settings()):
    if not all(math.isfinite(v) for v in (*command, *measured)):
        raise ValueError('nonfinite_velocity')
    nearest = (float(np.min(np.linalg.norm(np.asarray(points)[:, :2], axis=1)))-cfg.radius
               if len(points) else cfg.horizon)
    clearance = swept_clearance(points, *command, cfg)
    if abs(measured[0]) > .02:
        clearance = min(clearance, swept_clearance(points, *measured, cfg))
    speed = max(abs(command[0]), abs(measured[0]))
    stop = cfg.stand_off+speed*cfg.reaction_time+speed*speed/(2*cfg.brake_acceleration)
    scale = max(0., min(1., (clearance-stop)/cfg.slow_band))
    if nearest <= cfg.stand_off or scale < .08:
        scale = 0.
    # With no motion requested, permit a clear stationary robot to remain idle.
    if max(abs(command[0]), abs(command[1]), abs(measured[0]), abs(measured[1])) < .001:
        scale = 0. if nearest <= cfg.stand_off else 1.
    return scale, clearance, nearest
