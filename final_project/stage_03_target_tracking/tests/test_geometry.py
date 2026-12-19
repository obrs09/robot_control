import math
import unittest
import cv2
import numpy as np
from lighting_camera.model import intrinsics
from lighting_tag_perception.detector import TagDetector, dictionary


class PerceptionGeometryTests(unittest.TestCase):
    def setUp(self):
        self.k = intrinsics(640, 480, 1.05)
        self.detector = TagDetector()
        marker = (cv2.aruco.generateImageMarker(dictionary(), 0, 240)
                  if hasattr(cv2.aruco, 'generateImageMarker')
                  else cv2.aruco.drawMarker(dictionary(), 0, 240))
        self.marker = marker

    def project_image(self, rotation, translation):
        image_points = cv2.projectPoints(self.detector.points, rotation, translation, self.k, np.zeros(5))[0].reshape(4, 2)
        source = np.array([[0, 0], [239, 0], [239, 239], [0, 239]], np.float32)
        matrix = cv2.getPerspectiveTransform(source, image_points.astype(np.float32))
        return cv2.warpPerspective(self.marker, matrix, (640, 480), borderValue=255)

    def test_pinhole_projection(self):
        self.assertAlmostEqual(self.k[0, 0], 320 / math.tan(.525))
        self.assertEqual(self.k[0, 2], 320)
        self.assertEqual(self.k[1, 2], 240)
        with self.assertRaises(ValueError):
            intrinsics(640, 480, 0)

    def test_frontal_tag(self):
        position = np.array([.1, -.05, 2.5])
        image = self.project_image(np.array([math.pi, 0., 0.]), position)
        detections = self.detector.detect(image, self.k, np.zeros(5))
        self.assertEqual([d.tag_id for d in detections], [0])
        self.assertLess(np.linalg.norm(detections[0].translation-position), .04)

    def test_oblique_tag(self):
        rvec = np.array([2.85, .15, .35])
        position = np.array([-.25, .12, 2.0])
        detections = self.detector.detect(self.project_image(rvec, position), self.k, np.zeros(5))
        self.assertEqual(len(detections), 1)
        self.assertLess(np.linalg.norm(detections[0].translation-position), .05)
        expected = cv2.Rodrigues(rvec)[0]
        delta = detections[0].rotation @ expected.T
        error = math.acos(np.clip((np.trace(delta)-1)/2, -1, 1))
        self.assertLess(error, .12)

    def test_blank_and_bad_calibration(self):
        self.assertEqual(self.detector.detect(np.full((480, 640), 255, np.uint8), self.k, np.zeros(5)), [])
        with self.assertRaises(ValueError):
            self.detector.detect(self.marker, np.zeros((3, 3)), np.zeros(5))


if __name__ == '__main__':
    unittest.main()

