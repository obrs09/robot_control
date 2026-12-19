"""Regression for a lagging actuator repeatedly receiving replacement trajectories."""
import unittest
import numpy as np
from lighting_dual_gimbal.trajectory import CameraTrajectory


class TestCameraTrajectory(unittest.TestCase):
    def setUp(self):
        self.plan = CameraTrajectory([1., .6], [(-2., 2.), (-.8, .8)], .06)

    def test_new_segment_starts_where_previous_reference_reached(self):
        self.plan.segment(1., [0., 0.], [1., -.5])
        start, end = self.plan.segment(1.03, [.001, -.001], [1., -.5])
        np.testing.assert_allclose(start, [.03, -.018])
        np.testing.assert_allclose(end-start, [.06, -.036])

    def test_stalled_encoder_bounds_accumulated_command(self):
        for i in range(60):
            start, end = self.plan.segment(i*.03, [0., 0.], [1., -.5])
        np.testing.assert_allclose(start, [.25, -.15])
        self.assertLessEqual(end[0]-start[0], .060001)

    def test_hold_then_move_uses_measured_position(self):
        self.plan.segment(1., [1., .5], [1.5, .6])
        self.plan.previous = None
        start, end = self.plan.segment(2., [.37, -.26], [.38, -.24])
        np.testing.assert_allclose(start, [.37, -.26])
        np.testing.assert_allclose(end, [.38, -.24])


if __name__ == '__main__':
    unittest.main()
