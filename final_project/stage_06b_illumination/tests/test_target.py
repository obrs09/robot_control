"""Geometry, temporal validity, and idle-only parameter-update regression tests."""
import math
import unittest

import numpy as np

from lighting_illumination.target_math import (
    FreshSample, illumination_point, plane_axes, stationary_twist, validate_offsets)

try:
    from lighting_illumination.target_node import IlluminationTarget
    from lighting_tracking_interfaces.msg import TargetEstimate
    from lighting_orbit_interfaces.msg import OrbitStatus
    from nav_msgs.msg import Odometry
    from rclpy.parameter import Parameter
    HAS_ROS = True
except ModuleNotFoundError as exc:
    if exc.name != 'rclpy':
        raise
    HAS_ROS = False


class TargetMathTests(unittest.TestCase):
    def test_default_front_plane_semantics(self):
        point, right, up, normal = illumination_point([2., 0., 1.], [-1., 0., 0.], .15, .10)
        np.testing.assert_allclose(point, [2., -.15, 1.1])
        np.testing.assert_allclose(right, [0., -1., 0.])
        np.testing.assert_allclose(up, [0., 0., 1.])
        np.testing.assert_allclose(normal, [-1., 0., 0.])

    def test_base_yaw_change_preserves_world_point(self):
        angle = .73
        rotation = np.array([[math.cos(angle), -math.sin(angle), 0.],
                             [math.sin(angle), math.cos(angle), 0.], [0., 0., 1.]])
        center, normal = np.array([2., .4, 1.1]), np.array([-1., 0., 0.])
        a = illumination_point(center, normal, -.12, .22)[0]
        b = illumination_point(rotation @ center, rotation @ normal, -.12, .22)[0]
        np.testing.assert_allclose(rotation @ a, b, atol=1e-12)

    def test_sloped_plane_offset_is_on_plane_and_upward(self):
        center = np.array([2., .4, 1.])
        point, right, up, normal = illumination_point(center, [-1., .4, .3], .2, .1)
        self.assertAlmostEqual(float((point - center) @ normal), 0.)
        self.assertAlmostEqual(float(right @ up), 0.)
        self.assertAlmostEqual(float(np.linalg.norm(point - center)), math.hypot(.2, .1))
        self.assertGreater(up[2], 0.)

    def test_no_stable_upright_axis_rejected(self):
        for normal in ([0., 0., 1.], [0., 0., 0.], [float('nan'), 0., 0.]):
            with self.subTest(normal=normal), self.assertRaises(ValueError):
                plane_axes(normal)

    def test_limits_and_nonfinite(self):
        self.assertEqual(validate_offsets(.25, 0.), (.25, 0.))
        self.assertEqual(validate_offsets(.18, .24), (.18, .24))
        for offsets in ((.251, 0.), (0., -.251), (.25, .25),
                        (float('nan'), 0.), (0., float('inf')), (True, 0.), ('0.1', 0.)):
            with self.subTest(offsets=offsets), self.assertRaises(ValueError):
                validate_offsets(*offsets)

    def test_invalid_center_rejected(self):
        with self.assertRaises(ValueError):
            illumination_point([math.inf, 0., 1.], [-1., 0., 0.], .1, .1)

    def test_duplicate_never_refreshes_paused_clock(self):
        gate = FreshSample()
        self.assertTrue(gate.accept(1000000000, 1000000000, 10.)[0])
        self.assertFalse(gate.accept(1000000000, 1000000000, 10.3)[0])
        self.assertEqual(gate.received_wall, 10.)
        self.assertEqual(gate.reason(1000000000, 10.41), 'stale_receipt')
        self.assertFalse(gate.accept(1000000000, 1000000000, 10.5)[0])
        self.assertEqual(gate.reason(1000000000, 10.5), 'stale_receipt')

    def test_old_future_and_reordered_samples(self):
        gate = FreshSample()
        self.assertEqual(gate.reason(1000000000, 10.), 'missing_sample')
        self.assertEqual(gate.accept(1, 1000000000, 10.), (False, 'stale_header'))
        self.assertEqual(gate.accept(2000000000, 1000000000, 10.), (False, 'future_header'))
        self.assertTrue(gate.accept(1000000000, 1000000000, 10.)[0])
        self.assertFalse(gate.accept(990000000, 1010000000, 10.01)[0])
        self.assertEqual(gate.reason(1410000000, 10.1), 'stale_header')
        self.assertEqual(gate.reason(500000000, 10.1), 'future_header')
        self.assertTrue(gate.accept(1500000000, 1510000000, 10.2)[0])
        self.assertEqual(gate.reason(1510000000, 10.2), '')

    def test_motion_guard_uses_all_finite_velocity_components(self):
        self.assertTrue(stationary_twist([0., 0., 0.], [0., 0., 0.]))
        self.assertFalse(stationary_twist([0., .02, 0.], [0., 0., 0.]))
        self.assertFalse(stationary_twist([0., 0., 0.], [0., 0., .02]))
        self.assertFalse(stationary_twist([math.nan, 0., 0.], [0., 0., 0.]))
        self.assertFalse(stationary_twist([0., 0., 0.], [math.inf, 0., 0.]))


@unittest.skipUnless(HAS_ROS, 'source the ROS workspaces for callback regression tests')
class TargetCallbackTests(unittest.TestCase):
    """Exercise real ROS messages without a ROS graph, executor, or simulator."""
    def setUp(self):
        from types import SimpleNamespace
        self.now, self.wall = 1000000000, 10.
        self.node = IlluminationTarget.__new__(IlluminationTarget)
        self.node.offsets = (.15, .10)
        self.node.source = self.node.orbit = self.node.odom = None
        self.node.source_reason = 'waiting_for_target'
        self.node.output = None
        self.node.pending_new_observation = False
        self.node.source_gate = FreshSample()
        self.node.orbit_gate = FreshSample()
        self.node.odom_gate = FreshSample()
        self.node.clocks = lambda: (self.now, self.wall)
        self.outputs, self.statuses = [], []
        self.node.target_pub = SimpleNamespace(publish=self.outputs.append)
        self.node.status_pub = SimpleNamespace(publish=self.statuses.append)
        self.tag = TargetEstimate()
        self.tag.header.stamp.sec = 1
        self.tag.header.frame_id = 'base_link'
        self.tag.tag_id = 4
        self.tag.valid = True
        self.tag.pose.position.x, self.tag.pose.position.z = 2., 1.
        # Rotation -pi/2 about +Y: printed tag +Z points toward base -X.
        self.tag.pose.orientation.y = -math.sqrt(.5)
        self.tag.pose.orientation.w = math.sqrt(.5)
        self.node.receive_target(self.tag)
        orbit = OrbitStatus()
        orbit.header.stamp.sec = 1
        self.node.receive_orbit(orbit)
        odom = Odometry()
        odom.header.stamp.sec = 1
        self.node.receive_odom(odom)

    @staticmethod
    def parameters(right, up):
        return [Parameter('offset_right_m', value=right), Parameter('offset_up_m', value=up)]

    def test_output_preserves_observation_and_does_not_mutate_source(self):
        import json
        out = self.outputs[-1]
        self.assertTrue(out.valid)
        self.assertEqual(out.header, self.tag.header)
        self.assertEqual(self.tag.pose.position.y, 0.)
        self.assertEqual(self.tag.pose.position.z, 1.)
        self.assertAlmostEqual(out.pose.position.y, -.15)
        self.assertAlmostEqual(out.pose.position.z, 1.1)
        status = json.loads(self.statuses[-1].data)
        self.assertEqual(status['source_stamp_ns'], 1000000000)
        np.testing.assert_allclose(status['point_base'], [2., -.15, 1.1])
        self.assertEqual(status['plane_pose']['position'], [2., 0., 1.])

    def test_atomic_invalid_pair_leaves_both_offsets_unchanged(self):
        before = len(self.outputs)
        result = self.node.change_offsets(self.parameters(.25, .25))
        self.assertFalse(result.successful)
        self.assertEqual(self.node.offsets, (.15, .10))
        self.assertEqual(len(self.outputs), before)
        self.assertFalse(self.node.change_offsets(self.parameters(float('nan'), .1)).successful)
        self.assertFalse(self.node.change_offsets(self.parameters(0, .1)).successful)

    def test_idle_update_waits_for_new_stamp_and_duplicate_cannot_restore(self):
        self.assertTrue(self.node.change_offsets(self.parameters(-.15, .2)).successful)
        self.assertFalse(self.outputs[-1].valid)
        self.assertEqual(self.outputs[-1].header, self.tag.header)
        self.node.receive_target(self.tag)
        self.assertFalse(self.outputs[-1].valid)
        self.now += 100000000
        self.wall += .1
        self.tag.header.stamp.nanosec = 100000000
        self.node.receive_target(self.tag)
        self.assertTrue(self.outputs[-1].valid)
        self.assertAlmostEqual(self.outputs[-1].pose.position.y, .15)
        self.assertAlmostEqual(self.outputs[-1].pose.position.z, 1.2)

    def test_active_and_moving_guards(self):
        self.node.orbit.active = True
        self.assertFalse(self.node.change_offsets(self.parameters(.1, .1)).successful)
        self.node.orbit.active = False
        self.node.odom.twist.twist.angular.z = .02
        self.assertFalse(self.node.change_offsets(self.parameters(.1, .1)).successful)
        self.node.odom.twist.twist.angular.z = 0.
        self.node.odom.twist.twist.linear.y = .02
        self.assertFalse(self.node.change_offsets(self.parameters(.1, .1)).successful)

    def test_stale_odometry_and_orbit_do_not_authorize_update(self):
        for attribute in ('orbit_gate', 'odom_gate', 'source_gate'):
            gate = getattr(self.node, attribute)
            gate.received_wall = 9.
            with self.subTest(attribute=attribute):
                self.assertFalse(self.node.change_offsets(self.parameters(.1, .1)).successful)
            gate.received_wall = 10.

    def test_expired_target_invalidates_on_wall_clock_with_sim_clock_paused(self):
        self.wall = 10.41
        self.node.receive_target(self.tag)
        self.node.tick()
        out = self.outputs[-1]
        self.assertFalse(out.valid)
        self.assertEqual(out.reason, 'source_stale_receipt')
        self.assertEqual(out.header, self.tag.header)
        self.assertEqual((out.pose.position.x, out.pose.position.y, out.pose.position.z), (0., 0., 0.))

    def test_source_loss_invalidates_immediately_and_duplicates_do_not_resurrect(self):
        from copy import deepcopy
        lost = deepcopy(self.tag)
        lost.valid, lost.reason = False, 'target_not_found'
        self.node.receive_target(lost)
        self.assertFalse(self.outputs[-1].valid)
        self.assertEqual(self.outputs[-1].reason, 'source_target_not_found')
        self.node.receive_target(self.tag)
        self.assertFalse(self.outputs[-1].valid)


if __name__ == '__main__':
    unittest.main()
