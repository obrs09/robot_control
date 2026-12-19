"""Black-cube detection pipeline (Lab 2, Week 2, Part 2 - steps 3 & 4).

This module implements the classical image-processing pipeline required by the
lab, with no ROS dependency so it can be tested on saved images:

    thresholding -> component labeling -> edge detection -> Hough transforms
    -> centroid (u, v) extraction

Both the offline runner (``detect_image.py``) and the ROS 2 node
(``object_detection.py``) share this code.
"""

import cv2
import numpy as np


class Detection:
    """A single detected black object."""

    def __init__(self, centroid, bbox, area, contour, lines):
        self.centroid = centroid      # (u, v) image coordinates, float
        self.bbox = bbox              # (x, y, w, h)
        self.area = area              # pixel area of the component
        self.contour = contour        # largest external contour of the object
        self.lines = lines            # Hough line segments on the object edges


def detect_black_objects(frame,
                         min_area=800,
                         max_area_ratio=0.6,
                         dark_thresh=90,
                         blur_ksize=5,
                         morph_ksize=5):
    """Detect black objects on a light background and return their centroids.

    Parameters
    ----------
    frame : np.ndarray
        BGR image.
    min_area : int
        Minimum component area (pixels) to keep.
    max_area_ratio : float
        Reject components larger than this fraction of the image (background).
    dark_thresh : int
        A component is kept only if its mean grayscale intensity is below this
        value, i.e. it is actually "black" and not just a large light region.
    blur_ksize, morph_ksize : int
        Kernel sizes for median blur and morphological cleanup.

    Returns
    -------
    detections : list[Detection]
    stages : dict
        Intermediate images keyed by stage name, useful for debugging/plotting.
    """
    h, w = frame.shape[:2]
    max_area = max_area_ratio * h * w

    # --- 1. Thresholding (Otsu, inverted so black object -> white) ----------
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.medianBlur(gray, blur_ksize)
    _, binary = cv2.threshold(gray, 0, 255,
                              cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)

    # Morphological opening + closing removes grid lines / speckle and fills
    # small holes inside the object.
    kernel = np.ones((morph_ksize, morph_ksize), np.uint8)
    clean = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel, iterations=2)
    clean = cv2.morphologyEx(clean, cv2.MORPH_CLOSE, kernel, iterations=2)

    # --- 2. Connected-component labeling ------------------------------------
    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(
        clean, connectivity=8)

    detections = []
    object_mask = np.zeros_like(clean)

    for label in range(1, num_labels):  # skip background label 0
        area = stats[label, cv2.CC_STAT_AREA]
        if area < min_area or area > max_area:
            continue

        component = (labels == label).astype(np.uint8) * 255

        # Keep only genuinely dark components (the black cube), not light blobs.
        mean_intensity = cv2.mean(gray, mask=component)[0]
        if mean_intensity > dark_thresh:
            continue

        # Compactness check: reject sprawling background fragments.
        x = stats[label, cv2.CC_STAT_LEFT]
        y = stats[label, cv2.CC_STAT_TOP]
        bw = stats[label, cv2.CC_STAT_WIDTH]
        bh = stats[label, cv2.CC_STAT_HEIGHT]
        extent = area / float(bw * bh)
        if extent < 0.3:
            continue

        object_mask = cv2.bitwise_or(object_mask, component)

        # Centroid (u, v) from image moments of the component.
        moments = cv2.moments(component, binaryImage=True)
        if moments["m00"] == 0:
            continue
        cu = moments["m10"] / moments["m00"]
        cv_ = moments["m01"] / moments["m00"]

        contours, _ = cv2.findContours(component, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        contour = max(contours, key=cv2.contourArea) if contours else None

        # --- 3. Edge detection restricted to the object ---------------------
        edges = cv2.Canny(component, 50, 150)

        # --- 4. Hough transform to recover the straight object edges --------
        lines = cv2.HoughLinesP(edges, rho=1, theta=np.pi / 180,
                                threshold=40, minLineLength=30, maxLineGap=15)

        detections.append(Detection(centroid=(cu, cv_),
                                     bbox=(x, y, bw, bh),
                                     area=int(area),
                                     contour=contour,
                                     lines=lines))

    # Overall edge image of all detected objects (for visualization).
    edges_all = cv2.Canny(object_mask, 50, 150)

    stages = {
        "gray": gray,
        "binary": binary,
        "clean": clean,
        "object_mask": object_mask,
        "edges": edges_all,
    }
    return detections, stages


def annotate(frame, detections):
    """Draw contours, bounding boxes, Hough lines and centroids on a copy."""
    out = frame.copy()
    for i, det in enumerate(detections):
        if det.contour is not None:
            cv2.drawContours(out, [det.contour], -1, (0, 255, 0), 2)

        x, y, bw, bh = det.bbox
        cv2.rectangle(out, (x, y), (x + bw, y + bh), (255, 0, 0), 1)

        if det.lines is not None:
            for line in det.lines:
                x1, y1, x2, y2 = np.ravel(line)[:4]
                cv2.line(out, (int(x1), int(y1)), (int(x2), int(y2)),
                         (0, 165, 255), 1)

        u, v = det.centroid
        cu, cv_ = int(round(u)), int(round(v))
        cv2.drawMarker(out, (cu, cv_), (0, 0, 255),
                       markerType=cv2.MARKER_CROSS, markerSize=20, thickness=2)
        cv2.putText(out, f"#{i} ({cu},{cv_})", (cu + 12, cv_ - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    return out
