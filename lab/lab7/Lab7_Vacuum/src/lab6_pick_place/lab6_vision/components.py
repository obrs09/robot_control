"""Dark connected components from the Lab 2/6 camera pipeline."""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class Component:
    label: int
    center: tuple
    box: tuple
    area: int
    fill: float
    aspect: float


def has_large_hole(labels, label, box):
    """Reject a hollow marker inside the Lab 7 pickup area."""
    x, y, w, h = box
    roi = (labels[y:y+h, x:x+w] == label).astype(np.uint8)
    contours, hierarchy = cv2.findContours(roi, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hierarchy is None:
        return False
    outer_area = holes = 0.0
    for contour, links in zip(contours, hierarchy[0]):
        if links[3] < 0:
            outer_area += cv2.contourArea(contour)
        else:
            holes += cv2.contourArea(contour)
    return holes > 0.10 * outer_area


def component_candidates(image, threshold=80, *, reject_holes=False):
    """Rank every candidate by the area × fill score used in code_update."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    _, mask = cv2.threshold(gray, threshold, 255, cv2.THRESH_BINARY_INV)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    count, labels, stats, centers = cv2.connectedComponentsWithStats(mask, connectivity=8)
    height, width = mask.shape
    candidates = []
    for label in range(1, count):
        x, y, w, h, area = map(int, stats[label])
        if not 500 <= area <= 50000:
            continue
        if x <= 2 or y <= 2 or x + w >= width - 2 or y + h >= height - 2:
            continue
        fill = area / (w * h)
        aspect = max(w, h) / min(w, h)
        if fill < 0.35 or aspect > 4.0:
            continue
        box = (x, y, w, h)
        if reject_holes and has_large_hole(labels, label, box):
            continue
        candidates.append(Component(label, tuple(centers[label]), box, area, fill, aspect))
    candidates.sort(key=lambda c: c.area * c.fill, reverse=True)
    return candidates, mask, labels
