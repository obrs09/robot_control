"""Ideal Gazebo pinhole camera; not a physical-camera calibration."""
import math
import numpy as np


def intrinsics(width, height, horizontal_fov):
    if width < 2 or height < 2 or not 0 < horizontal_fov < math.pi:
        raise ValueError('Invalid camera dimensions or horizontal FOV')
    focal = width / (2.0 * math.tan(horizontal_fov / 2.0))
    return np.array([[focal, 0., width / 2.], [0., focal, height / 2.], [0., 0., 1.]])

