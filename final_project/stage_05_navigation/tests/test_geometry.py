import math
from types import SimpleNamespace
import unittest
import numpy as np
from lighting_obstacle_guard.geometry import Settings, scan_points, swept_clearance, evaluate


class GeometryTests(unittest.TestCase):
    def scan(self):
        return SimpleNamespace(angle_min=-math.pi, angle_max=math.pi, angle_increment=2*math.pi/719,
                               range_min=.1, range_max=8., ranges=[float('inf')]*720)

    def test_clear_scan_is_not_invalid(self):
        points = scan_points(self.scan())
        self.assertEqual(points.shape, (0, 3))
        self.assertEqual(evaluate(points, (.2, .1))[0], 1.)

    def test_unknown_measurements_fail_closed(self):
        for value in (float('nan'), -float('inf'), 0., 9.):
            scan = self.scan()
            scan.ranges[1] = value
            with self.assertRaises(ValueError):
                scan_points(scan)

    def test_missing_rear_coverage_rejected(self):
        scan = self.scan()
        scan.angle_max = math.pi/2
        with self.assertRaises(ValueError):
            scan_points(scan)

    def test_bad_angular_metadata_rejected(self):
        scan = self.scan()
        scan.angle_increment = .02
        with self.assertRaises(ValueError):
            scan_points(scan)

    def test_front_distance_includes_robot_footprint(self):
        clearance = swept_clearance(np.array([[1., 0.]]), .2, 0.)
        self.assertGreater(clearance, .60)
        self.assertLessEqual(clearance, .66)

    def test_side_obstacle_outside_swept_path_does_not_slow(self):
        self.assertEqual(evaluate(np.array([[.8, .7]]), (.15, 0.))[0], 1.)

    def test_arc_detects_obstacle_outside_straight_corridor(self):
        angle = .5
        points = np.array([[2*math.sin(angle), 2*(1-math.cos(angle))+.20]])
        self.assertEqual(swept_clearance(points, .15, 0.), Settings().horizon)
        self.assertLess(swept_clearance(points, .15, .075), 1.1)

    def test_reverse_checks_rear_not_front(self):
        points = np.array([[-.7, 0.]])
        self.assertEqual(evaluate(points, (.15, 0.))[0], 1.)
        self.assertLess(evaluate(points, (-.15, 0.))[0], 1.)

    def test_turning_near_side_obstacle_stops(self):
        self.assertEqual(evaluate(np.array([[0., .46]]), (0., .3))[0], 0.)

    def test_progressive_slowing_before_stop(self):
        scales = [evaluate(np.array([[d, 0.]]), (.15, 0.))[0] for d in (1.5, .9, .7, .5)]
        self.assertEqual(scales[0], 1.)
        self.assertTrue(0 < scales[2] < scales[1] < 1.)
        self.assertEqual(scales[-1], 0.)

    def test_actual_motion_still_checked_after_new_turn_request(self):
        points = np.array([[.6, 0.]])
        self.assertLess(evaluate(points, (0., .3), (.2, 0.))[0], .1)

    def test_nonfinite_velocity_rejected(self):
        with self.assertRaises(ValueError):
            evaluate(np.empty((0, 2)), (float('nan'), 0.))


if __name__ == '__main__':
    unittest.main()
