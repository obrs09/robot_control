"""Target-relative permitted centre region and validation, independent of ROS."""
import math
import numpy as np
from scipy.ndimage import binary_dilation

RESOLUTION = .05
SIZE = 240
ORIGIN = -6.
FRONT_LIMIT = math.radians(42.)


def wrap(value):
    return math.atan2(math.sin(value), math.cos(value))


def policy_grid(radius=2., rmax=4.8, low=-FRONT_LIMIT, high=FRONT_LIMIT):
    coords = ORIGIN+(np.arange(SIZE)+.5)*RESOLUTION
    x, y = np.meshgrid(coords, coords)
    r, angle = np.hypot(x, y), np.arctan2(y, x)
    allowed = (r >= radius-.15) & (r <= rmax) & (angle >= low) & (angle <= high)
    # Modest radius-deviation cost favours the requested arc when unobstructed.
    cost = np.minimum(35., np.abs(r-radius)*18.).astype(np.int8)
    # Nav2 global planning includes a .64 m circular footprint. Expand the
    # permitted centre region before feeding it as a virtual static boundary;
    # Nav2 inflation then restores the permitted centre region. Raw paths are
    # independently validated against the original unexpanded constraints.
    a = np.arange(-14, 15)*RESOLUTION
    dx, dy = np.meshgrid(a, a)
    expanded = binary_dilation(allowed, structure=dx*dx+dy*dy <= .67**2)
    return np.where(expanded, cost, 100).astype(np.int8)


def path_valid(points, radius, rmax, low, high):
    points = np.asarray(points)
    if len(points) < 2 or not np.all(np.isfinite(points)):
        return False
    # Inspect edges as well as vertices: a sparse path must not cross a hole.
    dense = []
    for a, b in zip(points[:-1], points[1:]):
        dense.extend(np.linspace(a, b, max(2, int(np.linalg.norm(b-a)/.025)+1)))
    dense = np.array(dense)
    r, theta = np.linalg.norm(dense, axis=1), np.arctan2(dense[:, 1], dense[:, 0])
    return bool(np.all((r >= radius-.20) & (r <= rmax+.03) & (theta >= low-.01) & (theta <= high+.01)))
