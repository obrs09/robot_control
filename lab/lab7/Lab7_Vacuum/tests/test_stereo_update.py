"""Checks for the updated Lab 2/6 detector on a four-object Lab 7 table."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
for package in ('lab6_pick_place', 'lab7_competition'):
    sys.path.insert(0, str(ROOT / 'src' / package))

from lab6_vision.components import component_candidates
from lab6_vision.files import stereo_files
from lab7_competition.course import Course
from lab7_competition.station_tags import station_tag_parameters
from lab7_competition.stereo import table_matches


class StereoUpdateTests(unittest.TestCase):
    def test_four_objects_with_different_largest_blob_in_each_view(self):
        station = Course(ROOT / 'src/lab7_competition/config/course.yaml').stations['a']
        xyz = np.array(station['slots_m'])
        ring = [.254, .012, .020]
        images, cameras = [], []
        for side, camera_x in enumerate((.15, .24)):
            image = np.full((480, 640, 3), 230, dtype=np.uint8)
            K = np.array([[850., 0, 320], [0, 850., 240], [0, 0, 1.]])
            H = np.diag([1., -1., -1., 1.])
            H[:3, 3] = [-camera_x, 0, .52]
            for i, target in enumerate([*xyz, ring]):
                pixel = K @ (H[:3, :3] @ target + H[:3, 3])
                u, v = np.rint(pixel[:2] / pixel[2]).astype(int)
                if i == 4:
                    cv2.rectangle(image, (u-23, v-23), (u+23, v+23), (25,)*3, -1)
                    cv2.rectangle(image, (u-15, v-15), (u+15, v+15), (230,)*3, -1)
                else:
                    radius = 23 if i == (0, 3)[side] else 16
                    cv2.circle(image, (u, v), radius, (25,)*3, -1)
            cv2.rectangle(image, (0, 12), (40, 52), (0,)*3, -1)
            cv2.circle(image, (80, 68), 6, (0,)*3, -1)
            all_blobs, _, _ = component_candidates(image)
            solid, _, _ = component_candidates(image, reject_holes=True)
            self.assertEqual(len(all_blobs), 5)
            self.assertEqual(len(solid), 4)
            expected_first = xyz[(0, 3)[side]]
            projected = K @ (H[:3, :3] @ expected_first + H[:3, 3])
            np.testing.assert_allclose(all_blobs[0].center, projected[:2]/projected[2], atol=.51)
            images.append(image)
            cameras.append((K, np.zeros(5), np.eye(3), np.c_[K, np.zeros(3)], H))
        matches = table_matches(*images, cameras, station)
        self.assertEqual(len(matches), 4)
        expected_order = xyz[np.argsort(xyz[:, 0])]
        reconstructed = np.array([m[0] for m in matches])
        np.testing.assert_allclose(reconstructed[:, :2], expected_order[:, :2], atol=.0008)
        # Rounding each centroid to a pixel can change disparity by one pixel.
        # At a 0.5 m depth and a 0.09 m baseline this corresponds to 3.3 mm in Z.
        np.testing.assert_allclose(reconstructed[:, 2], expected_order[:, 2], atol=.0034)
        blank = np.full_like(images[1], 230)
        self.assertEqual(table_matches(images[0], blank, cameras, station), [])

    def test_score_uses_fill_and_keeps_original_shape_filters(self):
        image = np.full((200, 280, 3), 255, np.uint8)
        cv2.rectangle(image, (10, 20), (47, 57), (0,)*3, -1)
        # Larger measured pixel area but a much lower bounding-box fill.
        pts = np.array([[78,20],[132,20],[132,36],[96,36],[96,74],[78,74]])
        cv2.fillPoly(image, [pts], (0,)*3)
        cv2.rectangle(image, (156, 15), (167, 110), (0,)*3, -1)
        components, _, _ = component_candidates(image)
        self.assertEqual(len(components), 2)
        self.assertLess(components[0].area, components[1].area)
        np.testing.assert_allclose(components[0].center, [28.5, 38.5], atol=.1)

    def test_lab2_files_fallback_override_and_incomplete_pair(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            desktop, package, config = (root/name for name in ('Desktop', 'package', 'course'))
            package.mkdir()
            config.mkdir()
            lab2 = {}
            for side in ('left', 'right'):
                (package / f'ost_{side}.yaml').touch()
                lab2[side] = desktop/'calibration'/side/f'{side}.yaml'
                lab2[side].parent.mkdir(parents=True)
            def load(settings):
                return stereo_files(settings, 'yaml', package, relative_to=config, desktop=desktop)
            self.assertEqual(load({})['left'], package/'ost_left.yaml')
            lab2['left'].touch()
            with self.assertRaisesRegex(FileNotFoundError, 'right.yaml'):
                load({})
            lab2['right'].touch()
            self.assertEqual(load({}), lab2)
            for side in lab2:
                (config/f'{side}.yaml').touch()
            local = {f'{side}_yaml':f'{side}.yaml' for side in lab2}
            self.assertEqual(load(local), {side:config/f'{side}.yaml' for side in lab2})
            with self.assertRaisesRegex(FileNotFoundError, 'left_yaml'):
                load(dict(local, left_yaml='missing.yaml'))
            self.assertEqual(stereo_files({}, 'tag_params', package, desktop=desktop),
                             {'left': None, 'right': None})
            for side in lab2:
                (desktop/f'apriltag_{side}_params.yaml').touch()
            self.assertEqual(stereo_files({}, 'tag_params', package, desktop=desktop)['right'],
                             desktop/'apriltag_right_params.yaml')
            inline = {side+'_tag_params': 'course' for side in lab2}
            self.assertEqual(stereo_files(inline, 'tag_params', package, desktop=desktop),
                             {'left': None, 'right': None})

    def test_lab2_tag_files_keep_detector_settings_and_isolate_station_frames(self):
        with tempfile.TemporaryDirectory() as temp:
            file = Path(temp)/'tag.yaml'
            params = {'family':'36h11', 'detector':{'decimate':1.5},
                      'tag':{'ids':[3, 1], 'sizes':[.09, .136], 'frames':['spare', 'tag_left']}}
            file.write_text(yaml.safe_dump({'apriltag_left':{'ros__parameters':params}}))
            for name in ('a', 'b', 'c'):
                output = station_tag_parameters(file, name, 'left', 1, .10)
                self.assertEqual(output['tag.ids'], [1])
                self.assertEqual(output['tag.sizes'], [.136])
                self.assertEqual(output['detector.decimate'], 1.5)
                self.assertEqual(json.loads(output['tag.frames']), [name+'_tag_left'])
            with self.assertRaisesRegex(ValueError, 'absent'):
                station_tag_parameters(file, 'b', 'left', 2, .13)
            with self.assertRaisesRegex(ValueError, 'apriltag_right'):
                station_tag_parameters(file, 'a', 'right', 1, .13)
            fallback = station_tag_parameters(None, 'b', 'right', 2, .102)
            self.assertEqual(fallback['tag.sizes'], [.102])
            self.assertEqual(json.loads(fallback['tag.frames']), ['b_tag_right'])


if __name__ == '__main__':
    unittest.main()
