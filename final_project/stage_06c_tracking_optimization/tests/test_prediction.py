"""Independent geometry checks for the bounded constant-twist predictor."""
import math
import unittest

import numpy as np

from lighting_tracking_optimization.prediction import compensate_angles, predict_target


PAN = (-2.6, 2.6)
TILT = (-.8, .8)


class PredictionTests(unittest.TestCase):
    def solution(self, target=(2., .3, 1.4), pivot=(.1, 0., 1.1),
                 twist=(0., 0., 0.), lift=0., horizon=.12, **kwargs):
        return compensate_angles(target, pivot, twist, lift, horizon, PAN, TILT, **kwargs)

    def test_stationary_preserves_original_look_at(self):
        solution = self.solution()
        self.assertAlmostEqual(solution.pan, math.atan2(.3, 1.9))
        self.assertAlmostEqual(solution.tilt, math.atan2(.3, math.hypot(1.9, .3)))
        self.assertEqual(solution.lead_pan, 0.)
        self.assertEqual(solution.lead_tilt, 0.)
        self.assertFalse(solution.limited or solution.lead_limited)

    def test_zero_horizon_does_not_advance_target_or_lift(self):
        solution = self.solution(twist=(.15, .02, .6), lift=.12, horizon=0.)
        np.testing.assert_allclose(solution.target_future, (2., .3, 1.4))
        np.testing.assert_allclose(solution.pivot_future, (.1, 0., 1.1))
        self.assertEqual(solution.pan, solution.current_pan)
        self.assertEqual(solution.tilt, solution.current_tilt)

    def test_straight_translation_is_inverse_base_displacement(self):
        result = predict_target((2., .5, 1.4), (.2, -.1, 0.), .2)
        np.testing.assert_allclose(result, (1.96, .52, 1.4), atol=1e-14)

    def test_yaw_is_exact_opposite_pan_rotation(self):
        solution = self.solution(target=(2., .6, 1.), pivot=(0., 0., 1.),
                                 twist=(0., 0., .5), horizon=.2)
        self.assertAlmostEqual(solution.pan, math.atan2(.6, 2.)-.1, places=13)
        self.assertAlmostEqual(solution.lead_pan, -.1, places=13)
        self.assertAlmostEqual(solution.tilt, 0.)

    def test_curved_motion_matches_integrated_body_velocity(self):
        target = np.array([2., -.3, 1.5])
        velocity = np.array([.2, .06])
        angular, duration = .8, .23
        # Numerical midpoint integration is independent of the closed form.
        times = (np.arange(20000)+.5)*duration/20000
        integrated = duration*np.array([
            np.mean(np.cos(angular*times)*velocity[0]-np.sin(angular*times)*velocity[1]),
            np.mean(np.sin(angular*times)*velocity[0]+np.cos(angular*times)*velocity[1])])
        c, s = math.cos(angular*duration), math.sin(angular*duration)
        expected = np.r_[np.array([[c,s],[-s,c]])@(target[:2]-integrated),target[2]]
        np.testing.assert_allclose(predict_target(target, (*velocity,angular), duration), expected, atol=1e-11)

    def test_constant_twist_composition_matches_single_prediction(self):
        target, twist = (2., -.2, 1.4), (.16, -.03, -.7)
        chained = predict_target(predict_target(target, twist, .1), twist, .15)
        np.testing.assert_allclose(chained, predict_target(target, twist, .25), atol=1e-13)

    def test_near_zero_yaw_is_continuous(self):
        exact_straight = predict_target((2., -.3, 1.4), (.2, .1, 0.), .25)
        for angular in (-1e-12, 1e-12):
            np.testing.assert_allclose(predict_target((2., -.3, 1.4), (.2, .1, angular), .25),
                                       exact_straight, atol=1e-11)

    def test_lift_lead_counters_rising_pivot(self):
        solution = self.solution(target=(2., 0., 1.2), pivot=(0., 0., 1.),
                                 lift=.15, horizon=.2)
        self.assertAlmostEqual(solution.tilt, math.atan2(.17, 2.))
        self.assertLess(solution.lead_tilt, 0.)
        down = self.solution(target=(2., 0., 1.2), pivot=(0., 0., 1.), lift=-.15, horizon=.2)
        self.assertGreater(down.lead_tilt, 0.)

    def test_combined_motion_prediction_reconstructs_world_ray(self):
        target, pivot = np.array([2., .5, 1.3]), np.array([.1, 0., 1.])
        solution = self.solution(target=target, pivot=pivot, twist=(.15,.02,.3), lift=.12, horizon=.2)
        axis = np.array([math.cos(solution.tilt)*math.cos(solution.pan),
                         math.cos(solution.tilt)*math.sin(solution.pan), math.sin(solution.tilt)])
        direction = solution.target_future-solution.pivot_future
        np.testing.assert_allclose(axis, direction/np.linalg.norm(direction), atol=1e-13)
        # Compare the angle error against using the uncompensated current aim.
        old = np.array([math.cos(solution.current_tilt)*math.cos(solution.current_pan),
                        math.cos(solution.current_tilt)*math.sin(solution.current_pan), math.sin(solution.current_tilt)])
        self.assertGreater(math.acos(float(old@axis)), .04)

    def test_lead_cap_is_separate_from_joint_reachability(self):
        solution = self.solution(target=(2.,0.,1.), pivot=(0.,0.,1.),
                                 twist=(0.,0.,1.5), horizon=.2, max_lead_rad=.08)
        self.assertAlmostEqual(solution.pan, -.08)
        self.assertAlmostEqual(solution.predicted_pan, -.3)
        self.assertTrue(solution.lead_limited)
        self.assertFalse(solution.limited)

    def test_future_joint_limit_is_reported_without_exceeding_travel(self):
        angle = 2.58
        solution = self.solution(target=(2*math.cos(angle),2*math.sin(angle),1.), pivot=(0.,0.,1.),
                                 twist=(0.,0.,-.5), horizon=.2)
        self.assertAlmostEqual(solution.pan, 2.6)
        self.assertTrue(solution.limited)
        self.assertFalse(solution.lead_limited)
        self.assertGreater(solution.predicted_pan, 2.6)

    def test_pi_crossing_has_small_lead_not_full_turn_jump(self):
        angle = math.pi-.02
        solution = compensate_angles((2*math.cos(angle),2*math.sin(angle),1.), (0.,0.,1.),
                                     (0.,0.,-.2),0.,.2,(-4.,4.),TILT)
        self.assertAlmostEqual(solution.lead_pan, .04, places=12)
        self.assertGreater(solution.pan, math.pi)
        self.assertFalse(solution.limited or solution.lead_limited)

    def test_out_of_range_current_target_remains_joint_limited(self):
        solution = self.solution(target=(-2., .1, 3.5), pivot=(0.,0.,1.))
        self.assertTrue(solution.limited)
        self.assertEqual(solution.pan, 2.6)
        self.assertEqual(solution.tilt, .8)

    def test_unreachable_distance_and_pan_singularity_rejected(self):
        for target in ((.1, 0., 1.), (0., 0., 2.)):
            with self.assertRaises(ValueError):
                self.solution(target=target, pivot=(0., 0., 1.))
        with self.assertRaisesRegex(ValueError,'target_too_close'):
            self.solution(target=(.37,0.,1.), pivot=(0.,0.,1.), twist=(.2,0.,0.),horizon=.2)

    def test_nonfinite_and_invalid_shapes_rejected(self):
        for value in (math.nan, math.inf, -math.inf):
            for keyword in ('lift', 'horizon'):
                with self.assertRaises(ValueError): self.solution(**{keyword:value})
            with self.assertRaises(ValueError): self.solution(target=(2., value, 1.))
            with self.assertRaises(ValueError): self.solution(twist=(0., 0., value))
            with self.assertRaises(ValueError): self.solution(pivot=(0., value, 1.))
        with self.assertRaises(ValueError): predict_target((1.,2.), (0.,0.,0.),.1)
        with self.assertRaises(ValueError): predict_target((1.,2.,3.), (0.,0.),.1)

    def test_velocity_envelopes_reject_rather_than_clip(self):
        for twist in ((1.01,0.,0.), (.8,.8,0.), (0.,0.,2.01)):
            with self.assertRaisesRegex(ValueError,'base_speed_out_of_range'):
                self.solution(twist=twist)
        for lift in (-.251, .251):
            with self.assertRaisesRegex(ValueError,'lift_speed_out_of_range'):
                self.solution(lift=lift)

    def test_parameter_bounds_are_validated(self):
        for horizon in (-.01, .251, True, '0.1'):
            with self.assertRaises(ValueError): self.solution(horizon=horizon)
        for keyword, value in (('max_lead_rad',-.1),('max_lead_rad',.251),
                               ('min_distance',0.),('max_linear_speed',0.),
                               ('max_angular_speed',math.inf),('max_lift_speed',.3)):
            with self.assertRaises(ValueError): self.solution(**{keyword:value})
        with self.assertRaises(ValueError):
            compensate_angles((2.,0.,1.),(0.,0.,1.),(0.,0.,0.),0.,.1,(1.,-1.),TILT)

    def test_inputs_are_not_modified(self):
        target, pivot, twist = np.array([2.,.2,1.]), np.array([0.,0.,1.]), np.array([.1,0.,.2])
        copies = [item.copy() for item in (target,pivot,twist)]
        self.solution(target=target,pivot=pivot,twist=twist,lift=.1)
        for value, original in zip((target,pivot,twist),copies):
            np.testing.assert_array_equal(value,original)


if __name__ == '__main__': unittest.main()
