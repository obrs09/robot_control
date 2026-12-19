"""Bounded kinematic lead for a stationary world target, without ROS.

The body twist is measured in the current base frame. A constant-twist SE(2)
prediction compensates the base motion over a short command/actuator delay;
the pivot height advances using measured lift speed over the same interval.
No target motion, commanded base velocity, or simulator truth is assumed.
"""
from dataclasses import dataclass
import math

import numpy as np


def _number(value, name):
    if isinstance(value, (bool, str)):
        raise ValueError('invalid_' + name)
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError('invalid_' + name) from error
    if not math.isfinite(result):
        raise ValueError('invalid_' + name)
    return result


def _vector(value, name):
    try:
        result = np.asarray(value, dtype=float)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError('invalid_' + name) from error
    if result.shape != (3,) or not np.all(np.isfinite(result)):
        raise ValueError('invalid_' + name)
    return result


def _bounds(values, name):
    try:
        low, high = values
    except (TypeError, ValueError) as error:
        raise ValueError('invalid_' + name) from error
    low, high = _number(low, name), _number(high, name)
    if low >= high:
        raise ValueError('invalid_' + name)
    return low, high


def _horizon(value):
    value = _number(value, 'horizon')
    if not 0. <= value <= .25:
        raise ValueError('horizon_out_of_range')
    return value


def predict_target(target, twist, horizon, max_linear_speed=1., max_angular_speed=2.):
    """Express a static world point in the base frame after ``horizon`` seconds.

    ``twist`` is (body vx m/s, body vy m/s, yaw rate rad/s). The integrated
    translation is integral(R(w*t) v dt); the returned point is
    R(-w*horizon) (target - translation). Speeds outside the supplied envelope
    are rejected, never silently limited to produce a plausible prediction.
    """
    target = _vector(target, 'target')
    vx, vy, angular = _vector(twist, 'twist')
    horizon = _horizon(horizon)
    max_linear_speed = _number(max_linear_speed, 'max_linear_speed')
    max_angular_speed = _number(max_angular_speed, 'max_angular_speed')
    if max_linear_speed <= 0. or max_angular_speed <= 0.:
        raise ValueError('invalid_speed_envelope')
    if math.hypot(vx, vy) > max_linear_speed or abs(angular) > max_angular_speed:
        raise ValueError('base_speed_out_of_range')
    angle = angular * horizon
    if abs(angle) < 1e-4:
        # sinc(theta) and (1-cos(theta))/theta are stable at zero yaw rate.
        square = angle * angle
        a = horizon * (1. - square/6. + square*square/120.)
        b = horizon * angle * (.5 - square/24. + square*square/720.)
    else:
        a = horizon * math.sin(angle) / angle
        b = horizon * (1. - math.cos(angle)) / angle
    translation_x, translation_y = a*vx-b*vy, b*vx+a*vy
    dx, dy = target[0]-translation_x, target[1]-translation_y
    cosine, sine = math.cos(angle), math.sin(angle)
    return np.array([cosine*dx+sine*dy, -sine*dx+cosine*dy, target[2]])


def _look_at(target, pivot, min_distance):
    delta = target - pivot
    if np.linalg.norm(delta) < min_distance:
        raise ValueError('target_too_close')
    planar = math.hypot(delta[0], delta[1])
    if planar < .001:
        raise ValueError('pan_singularity')
    # Existing mount: vertical pan, then tilt about local -Y, +X light axis.
    return math.atan2(delta[1], delta[0]), math.atan2(delta[2], planar)


def _clip(value, bounds):
    return max(bounds[0], min(bounds[1], value))


@dataclass(frozen=True)
class CompensatedAim:
    pan: float
    tilt: float
    current_pan: float
    current_tilt: float
    predicted_pan: float
    predicted_tilt: float
    lead_pan: float
    lead_tilt: float
    limited: bool
    lead_limited: bool
    target_future: np.ndarray
    pivot_future: np.ndarray


def compensate_angles(target, pivot, twist, lift_velocity, horizon,
                      pan_limits, tilt_limits, min_distance=.35,
                      max_lead_rad=.15, max_linear_speed=1.,
                      max_angular_speed=2., max_lift_speed=.25):
    """Return a short lead command with the original mount's look-at signs.

    ``limited`` means either the current or predicted target needs angles
    outside joint travel. ``lead_limited`` means the requested correction was
    clipped to +/-max_lead_rad. These are deliberately separate: capping a
    correction is not itself a target-reachability failure. ``lead_pan`` and
    ``lead_tilt`` are the effective changes from the bounded current command.

    Future pan is unwrapped to the closest equivalent current geometric pan,
    so crossing +/-pi cannot generate a spurious full-turn correction. The
    mechanical joint bounds are still applied; they are not periodic limits.
    """
    target, pivot = _vector(target, 'target'), _vector(pivot, 'pivot')
    horizon = _horizon(horizon)
    lift_velocity = _number(lift_velocity, 'lift_velocity')
    max_lift_speed = _number(max_lift_speed, 'max_lift_speed')
    min_distance = _number(min_distance, 'min_distance')
    max_lead_rad = _number(max_lead_rad, 'max_lead_rad')
    if not 0. < max_lift_speed <= .25:
        raise ValueError('invalid_lift_speed_envelope')
    if abs(lift_velocity) > max_lift_speed:
        raise ValueError('lift_speed_out_of_range')
    if min_distance <= 0.:
        raise ValueError('invalid_min_distance')
    if not 0. <= max_lead_rad <= .25:
        raise ValueError('invalid_max_lead')
    pan_limits, tilt_limits = _bounds(pan_limits, 'pan_limits'), _bounds(tilt_limits, 'tilt_limits')
    future_target = predict_target(target, twist, horizon, max_linear_speed, max_angular_speed)
    future_pivot = pivot.copy()
    future_pivot[2] += lift_velocity * horizon
    current_pan_raw, current_tilt_raw = _look_at(target, pivot, min_distance)
    future_pan_raw, future_tilt = _look_at(future_target, future_pivot, min_distance)
    pan_difference = math.atan2(math.sin(future_pan_raw-current_pan_raw),
                                math.cos(future_pan_raw-current_pan_raw))
    future_pan = current_pan_raw + pan_difference
    tilt_difference = future_tilt-current_tilt_raw
    pan_lead = _clip(pan_difference, (-max_lead_rad, max_lead_rad))
    tilt_lead = _clip(tilt_difference, (-max_lead_rad, max_lead_rad))
    current_pan, current_tilt = _clip(current_pan_raw, pan_limits), _clip(current_tilt_raw, tilt_limits)
    pan = _clip(current_pan_raw+pan_lead, pan_limits)
    tilt = _clip(current_tilt_raw+tilt_lead, tilt_limits)
    limited = any(value < bounds[0]-1e-8 or value > bounds[1]+1e-8
                  for value, bounds in ((current_pan_raw, pan_limits), (current_tilt_raw, tilt_limits),
                                        (future_pan, pan_limits), (future_tilt, tilt_limits)))
    lead_limited = abs(pan_lead-pan_difference) > 1e-12 or abs(tilt_lead-tilt_difference) > 1e-12
    return CompensatedAim(pan, tilt, current_pan, current_tilt, future_pan, future_tilt,
                          pan-current_pan, tilt-current_tilt, limited, lead_limited,
                          future_target, future_pivot)
