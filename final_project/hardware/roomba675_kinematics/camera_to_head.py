"""Nominal two-screw Roomba 675 installation. Distances in mm, angles in degrees.

This geometry is shared by the offline calculator and the console. Angles are physical angles relative to
level/forward. Output matrices multiply homogeneous column vectors.
See geometry.md for frames, source dimensions and photographic approximations.
"""

import argparse
from math import atan2, cos, degrees, hypot, isfinite, radians, sin


def translate(x, y, z):
    return ((1, 0, 0, x), (0, 1, 0, y), (0, 0, 1, z), (0, 0, 0, 1))


def compose(*matrices):
    result = translate(0, 0, 0)
    for matrix in matrices:
        columns = tuple(zip(*matrix))
        result = tuple(tuple(sum(a * b for a, b in zip(row, col)) for col in columns)
                       for row in result)
    return result


def inverse_rigid(matrix):
    translation = [row[3] for row in matrix[:3]]
    rotation_t = zip(*(row[:3] for row in matrix[:3]))
    return tuple(row + (-sum(a * b for a, b in zip(row, translation)),)
                 for row in rotation_t) + ((0, 0, 0, 1),)


def dh(theta_deg, d, a, alpha_deg):
    """Standard DH, Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    ct, st = cos(radians(theta_deg)), sin(radians(theta_deg))
    ca, sa = cos(radians(alpha_deg)), sin(radians(alpha_deg))
    return ((ct, -st * ca, st * sa, a * ct),
            (st, ct * ca, -ct * sa, a * st),
            (0, sa, ca, d),
            (0, 0, 0, 1))


OPTICAL_TO_FORWARD_LEFT_UP = ((0, 0, 1, 0), (-1, 0, 0, 0),
                              (0, -1, 0, 0), (0, 0, 0, 1))

# Wheel-axle midpoint to the neutral lamp pivot, in plan (geometry.md: B→S→H).
HEAD_X_MM, HEAD_Y_MM = 127 - 56, 14


def transforms(lift=0, camera_pan=0, camera_tilt=0, head_pan=0, head_tilt=0,
               tray_forward=0):
    if not 0 <= lift <= 200:
        raise ValueError("lift must be between 0 and 200 mm")
    if not -6 <= tray_forward <= 6:
        raise ValueError("tray adjustment must be between -6 and +6 mm")
    # Both branches start at the midpoint of the two fixed chassis screws.
    screw_from_camera = compose(
        translate(-29 + tray_forward, 9, 73),
        dh(camera_pan, 36, 13, 90), dh(camera_tilt, 0, 0, -90),
        translate(21, 0, 17), OPTICAL_TO_FORWARD_LEFT_UP)
    screw_from_platform = compose(translate(-56, 14, 41),
                                  dh(0, 321 + lift, 0, 0))
    screw_from_head = compose(screw_from_platform,
                              dh(head_pan, 82, 0, 90), dh(head_tilt, 0, 0, -90))
    platform_from_camera = compose(inverse_rigid(screw_from_platform), screw_from_camera)
    head_from_camera = compose(inverse_rigid(screw_from_head), screw_from_camera)
    return {"G_from_C": platform_from_camera, "H_from_C": head_from_camera,
            "C_from_H": inverse_rigid(head_from_camera)}


def lamp_angles(camera_pan, camera_tilt, lift=0., distance_mm=None, tray_forward=0.):
    """Aim the nominal lamp beam from its pitch pivot. Return degrees left and up.

    A finite distance is measured from the lens along optical +Z. None transforms
    a direction (homogeneous w=0), so translation and lift have no effect.
    """
    if not all(isfinite(v) for v in (camera_pan, camera_tilt, lift, tray_forward)):
        raise ValueError("云台几何输入必须是有限数值")
    if distance_mm is not None and (not isfinite(distance_mm) or distance_mm <= 0):
        raise ValueError("目标距离必须是有限正数")
    matrix = transforms(lift, camera_pan, camera_tilt, tray_forward=tray_forward)["H_from_C"]
    x, y, z = (row[2] if distance_mm is None else row[2]*distance_mm+row[3]
               for row in matrix[:3])
    horizontal = hypot(x, y)
    if horizontal < 1e-9 or not all(isfinite(v) for v in (horizontal,z)):
        raise ValueError("目标垂直于水平面或与灯头重合，水平指向不确定")
    return degrees(atan2(y,x)), degrees(atan2(z,horizontal))


def camera_ray(camera_pan, pitch_down, image_x, image_y, tray_forward=0.):
    """Lens origin (m) and ray in chassis axes. Height zero is the retracted lamp pivot.

    image_x/y are normalized pinhole coordinates, right/down in the exposure.
    """
    matrix = transforms(camera_pan=camera_pan, camera_tilt=-pitch_down,
                        tray_forward=tray_forward)["H_from_C"]
    origin = ((matrix[0][3] + HEAD_X_MM)/1000, (matrix[1][3] + HEAD_Y_MM)/1000,
              matrix[2][3]/1000)
    ray = tuple(row[0]*image_x + row[1]*image_y + row[2] for row in matrix[:3])
    return origin, ray


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lift", type=float, default=0, help="extension above retracted stop, mm")
    parser.add_argument("--camera-pan", type=float, default=0, help="front camera, degrees left")
    parser.add_argument("--camera-tilt", type=float, default=0, help="front camera, degrees up")
    parser.add_argument("--head-pan", type=float, default=0, help="top head, degrees left")
    parser.add_argument("--head-tilt", type=float, default=0, help="top head, degrees up")
    parser.add_argument("--tray-forward", type=float, default=0, help="tray displacement, mm forward")
    args = parser.parse_args()
    try:
        matrices = transforms(**vars(args))
    except ValueError as error:
        parser.error(str(error))
    for name, matrix in matrices.items():
        print(name)
        for row in matrix:
            print(" ".join(f"{value if abs(value) > 0.00005 else 0:10.4f}" for value in row))


if __name__ == "__main__":
    main()
