"""Unicycle circle control. No ROS, simulator coordinates or target truth."""
from dataclasses import dataclass
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clip(value, low, high):
    return max(low, min(high, value))


def validate_request(radius, speed, angle, direction):
    if not all(math.isfinite(v) for v in (radius, speed, angle)):
        raise ValueError('Parameters must be finite')
    if not 1.5 <= radius <= 3.5:
        raise ValueError('Radius must be 1.5 to 3.5 m')
    if not .04 <= speed <= .20:
        raise ValueError('Speed must be 0.04 to 0.20 m/s')
    if not math.radians(5) <= angle <= math.radians(60):
        raise ValueError('Arc must be 5 to 60 degrees; this single tag does not support a full circle')
    if direction not in (-1, 1):
        raise ValueError('Direction must be +1 (ccw) or -1 (cw)')


def check_front_arc(start_angle, sweep, direction, limit):
    """Both endpoints must lie in one unwrapped front sector (no back-side path)."""
    end = start_angle + direction * sweep
    if abs(start_angle) > limit or abs(end) > limit:
        raise ValueError(f'Arc leaves tag front sector (+/-{math.degrees(limit):.0f} deg): '
                         f'start {math.degrees(start_angle):.1f}, end {math.degrees(end):.1f}. '
                         'Use the opposite direction or a smaller angle.')


@dataclass
class Command:
    linear: float
    angular: float
    bearing_error: float


def radial_entry(x, y, radius):
    distance, beta = math.hypot(x, y), math.atan2(y, x)
    # Face the target first, even when reversing or starting a second arc.
    linear = clip(.45 * (distance-radius), -.12, .12)
    linear *= max(0., math.cos(beta)) ** 4
    return Command(linear, clip(.9*beta, -.25, .25), beta)


def circle_command(x, y, radius, speed, direction, align=False):
    distance = math.hypot(x, y)
    if not all(math.isfinite(v) for v in (x, y)) or distance < .5:
        raise ValueError('Target is too close or invalid')
    beta = math.atan2(y, x)
    # r_dot=-v*cos(beta), beta_dot=v*sin(beta)/r-w.
    # For r>R, desired bearing moves toward the target, reducing the radius.
    desired = direction * (math.pi/2 - math.atan2(.45*(distance-radius), speed))
    error = wrap(beta-desired)
    linear = 0. if align else speed * max(0., math.cos(error)) ** 2
    angular = linear*math.sin(beta)/distance + 1.2*error
    return Command(linear, clip(angular, -.25, .25), error)


def brake_speed(speed, remaining_angle, radius):
    # Smooth end approach, then a hard zero at the angular tolerance.
    return min(speed, max(.025, .65 * radius * max(0., remaining_angle)))
