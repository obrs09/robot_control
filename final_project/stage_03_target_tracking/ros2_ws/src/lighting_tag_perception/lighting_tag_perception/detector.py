"""OpenCV AprilTag 36h11 decoding and planar PnP; no simulation truth input."""
from dataclasses import dataclass
import cv2
import numpy as np


@dataclass
class Observation:
    tag_id: int
    corners: np.ndarray
    rotation: np.ndarray
    translation: np.ndarray
    error: float


def dictionary():
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


class TagDetector:
    def __init__(self, tag_size=0.32, min_side_px=16., max_error_px=1.5):
        if not np.isfinite(tag_size) or tag_size <= 0:
            raise ValueError('tag_size must be positive')
        if not np.isfinite(min_side_px) or min_side_px <= 0 or not np.isfinite(max_error_px) or max_error_px <= 0:
            raise ValueError('Detection quality limits must be positive and finite')
        self.min_side_px = min_side_px
        self.max_error_px = max_error_px
        half = tag_size / 2.
        # Required ordering for SOLVEPNP_IPPE_SQUARE, matching ArUco corners.
        self.points = np.array([[-half, half, 0.], [half, half, 0.],
                                [half, -half, 0.], [-half, -half, 0.]], np.float64)
        self.parameters = (cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, 'ArucoDetector')
                           else cv2.aruco.DetectorParameters_create())
        # Use OpenCV's AprilTag quad extraction, not its generic ArUco contour
        # extractor; the latter missed the small rendered tag in our scene.
        self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        self.parameters.cornerRefinementWinSize = 3
        self.parameters.cornerRefinementMaxIterations = 30
        self.parameters.cornerRefinementMinAccuracy = .01
        self.dictionary = dictionary()
        self.engine = (cv2.aruco.ArucoDetector(self.dictionary, self.parameters)
                       if hasattr(cv2.aruco, 'ArucoDetector') else None)

    def detect(self, gray, k, distortion):
        if gray.ndim != 2 or gray.dtype != np.uint8:
            raise ValueError('Expected uint8 grayscale image')
        k = np.asarray(k, np.float64).reshape(3, 3)
        distortion = np.asarray(distortion, np.float64)
        if not np.all(np.isfinite(k)) or k[0, 0] <= 0 or k[1, 1] <= 0 or not np.all(np.isfinite(distortion)):
            raise ValueError('Invalid camera calibration')
        if self.engine:
            corners, ids, _ = self.engine.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.parameters)
        accepted = []
        if ids is None:
            return accepted
        for raw_corners, tag_id in zip(corners, ids.ravel()):
            pixels = raw_corners.reshape(4, 2).astype(np.float64)
            sides = np.linalg.norm(pixels - np.roll(pixels, 1, axis=0), axis=1)
            if np.min(sides) < self.min_side_px:
                continue
            # Check both planar solutions, and ITERATIVE for a frontal IPPE
            # degeneracy. Select a positive-depth solution by reprojection error.
            candidates = []
            try:
                result = cv2.solvePnPGeneric(self.points, pixels, k, distortion,
                                            flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if result[0]:
                    candidates.extend(zip(result[1], result[2]))
                ok, rvec, tvec = cv2.solvePnP(self.points, pixels, k, distortion,
                                            flags=cv2.SOLVEPNP_ITERATIVE)
                if ok:
                    candidates.append((rvec, tvec))
            except cv2.error:
                continue
            best = None
            for rvec, tvec in candidates:
                rotation = cv2.Rodrigues(rvec)[0]
                translation = tvec.reshape(3)
                if not np.all(np.isfinite(rotation)) or not np.all(np.isfinite(translation)):
                    continue
                if np.min((self.points @ rotation.T + translation)[:, 2]) <= .05:
                    continue
                projected = cv2.projectPoints(self.points, rvec, tvec, k, distortion)[0].reshape(4, 2)
                error = float(np.sqrt(np.mean(np.sum((projected - pixels) ** 2, axis=1))))
                if error <= self.max_error_px and (best is None or error < best.error):
                    best = Observation(int(tag_id), pixels, rotation, translation, error)
            if best is not None:
                accepted.append(best)
        return accepted

