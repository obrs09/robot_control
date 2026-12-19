"""Independent analytic checks of the projected beam geometry."""
import math
import importlib.util
import json
from collections import OrderedDict
from copy import deepcopy
from types import MethodType, SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np
from lighting_illumination.beam_geometry import cone_footprint, ray_plane, solve_beam

HAS_ROS = importlib.util.find_spec('rclpy') is not None
if HAS_ROS:
    from rclpy.time import Time
    from geometry_msgs.msg import TransformStamped
    from visualization_msgs.msg import Marker
    from lighting_tracking_interfaces.msg import TargetEstimate
    from lighting_illumination.beam_node import IlluminationBeam


class BeamGeometryTests(unittest.TestCase):
    def test_normal_incidence_radius_and_area(self):
        solution = solve_beam([0, 0, 1], [1, 0, 0], [2, 0, 1], [-1, 0, 0], [2, 0, 1])
        np.testing.assert_allclose(solution.hit, [2, 0, 1])
        self.assertEqual(solution.pointing_error, 0.)
        self.assertEqual(solution.position_error, 0.)
        for p in solution.ring:
            self.assertAlmostEqual(p[0], 2.)
            self.assertAlmostEqual(np.linalg.norm(p - solution.hit), 2 * math.tan(math.radians(5)))

    def test_actual_ray_does_not_snap_to_requested_point(self):
        solution = solve_beam([0, 0, 0], [1, 0, 0], [2, 0, 0], [-1, 0, 0], [2, .15, .1])
        np.testing.assert_allclose(solution.hit, [2, 0, 0])
        self.assertAlmostEqual(solution.position_error, math.hypot(.15, .1))
        self.assertAlmostEqual(solution.pointing_error, math.atan2(math.hypot(.15, .1), 2.))

    def test_tilted_plane_exact_solution(self):
        # Plane x + z = 3; lamp ray from (0,0,1) crosses at x=2.
        solution = solve_beam([0, 0, 1], [1, 0, 0], [3, 0, 0], [-1, 0, -1], [2, 0, 1])
        np.testing.assert_allclose(solution.hit, [2, 0, 1])
        for p in solution.ring:
            self.assertAlmostEqual(p[0] + p[2], 3.)

    def test_off_axis_aligned_ray(self):
        desired = np.array([3., -.2, 1.4])
        origin = np.array([.5, .5, .8])
        solution = solve_beam(origin, desired - origin, [3, 0, 1], [-1, 0, 0], desired)
        np.testing.assert_allclose(solution.hit, desired, atol=1e-12)
        self.assertLess(solution.position_error, 1e-12)
        self.assertLess(solution.pointing_error, 2e-8)

    def test_misses_and_back_face_rejected(self):
        cases = [([0, 1, 0], [2, 0, 0], [-1, 0, 0], 'parallel'),
                 ([-1, 0, 0], [2, 0, 0], [-1, 0, 0], 'back_face'),
                 ([1, 0, 0], [-2, 0, 0], [-1, 0, 0], 'back_face'),
                 ([1, 0, 0], [20, 0, 0], [-1, 0, 0], 'out_of_range')]
        for axis, center, normal, reason in cases:
            with self.subTest(reason=reason), self.assertRaisesRegex(ValueError, reason):
                ray_plane([0, 0, 0], axis, center, normal)

    def test_backward_intersection_even_when_backface_disabled(self):
        with self.assertRaisesRegex(ValueError, 'behind_light'):
            ray_plane([0, 0, 0], [-1, 0, 0], [2, 0, 0], [-1, 0, 0], front_only=False)

    def test_nonfinite_degenerate_and_off_plane_rejected(self):
        for bad in ([math.nan, 0, 0], [math.inf, 0, 0], [0, 0, 0], [1, 2]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                ray_plane([0, 0, 0], bad, [2, 0, 0], [-1, 0, 0])
        with self.assertRaisesRegex(ValueError, 'off_plane'):
            solve_beam([0, 0, 0], [1, 0, 0], [2, 0, 0], [-1, 0, 0], [2.1, 0, 0])

    def test_grazing_cone_is_clipped_without_fake_points(self):
        # Central ray hits within 10m, but cone edges straddle the plane direction.
        ring = cone_footprint([0, 0, 0], [.05, 1, 0], [.1, 0, 0], [-1, 0, 0])
        self.assertTrue(any(p is None for p in ring))
        self.assertTrue(any(p is not None for p in ring))
        for p in ring:
            if p is not None:
                self.assertAlmostEqual(p[0], .1)
                self.assertLessEqual(np.linalg.norm(p), 10.)

    def test_parameter_validation(self):
        for angle in (0., -1., 31., math.nan):
            with self.subTest(angle=angle), self.assertRaises(ValueError):
                cone_footprint([0, 0, 0], [1, 0, 0], [2, 0, 0], [-1, 0, 0], angle)
        for samples in (3, 300, 12.5):
            with self.subTest(samples=samples), self.assertRaises(ValueError):
                cone_footprint([0, 0, 0], [1, 0, 0], [2, 0, 0], [-1, 0, 0], samples=samples)


@unittest.skipUnless(HAS_ROS, 'ROS message packages require project common.sh')
class BeamCallbackTests(unittest.TestCase):
    """Exercise real node callbacks with deterministic clocks and TF, without a graph."""
    def setUp(self):
        self.wall_patch = patch('lighting_illumination.beam_node.time.monotonic', return_value=10.)
        self.wall = self.wall_patch.start()
        self.addCleanup(self.wall_patch.stop)
        self.sim_now = 1_000_000_000
        self.light_age = 0
        cfg = {'fixed_frame': 'odom', 'base_frame': 'base_link', 'light_frame': 'light_frame',
               'target_timeout': .45, 'transform_timeout': .2, 'half_angle_deg': 5.,
               'ring_samples': 48, 'max_distance': 10., 'update_rate': 20.}
        marker_messages, status_messages = [], []
        self.node = SimpleNamespace(
            cfg=cfg, messages={'plane': OrderedDict(), 'desired': OrderedDict()},
            last_stamp={'plane': -1, 'desired': -1}, last_ros_time=self.sim_now,
            reason='waiting_for_target',
            get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=self.sim_now)),
            marker_pub=SimpleNamespace(publish=lambda value: marker_messages.append(deepcopy(value))),
            status_pub=SimpleNamespace(publish=lambda value: status_messages.append(deepcopy(value))),
            buffer=SimpleNamespace(lookup_transform=self.transform))
        self.markers, self.statuses = marker_messages, status_messages
        for name in ('receive', 'base_status', 'publish_status', 'clear', 'tick', 'markers'):
            setattr(self.node, name, MethodType(getattr(IlluminationBeam, name), self.node))

    def transform(self, target, source, requested_time):
        self.assertEqual(target, 'odom')
        tf = TransformStamped()
        tf.header.frame_id = target
        tf.child_frame_id = source
        tf.header.stamp = Time(nanoseconds=self.sim_now - self.light_age).to_msg()
        tf.transform.rotation.w = 1.
        if source == 'light_frame':
            tf.transform.translation.z = 1.
        return tf

    def target(self, stamp=None, desired=False):
        message = TargetEstimate()
        message.valid = True
        message.tag_id = 0
        message.reason = 'tracking'
        message.header.frame_id = 'base_link'
        message.header.stamp = Time(nanoseconds=stamp or self.sim_now).to_msg()
        message.pose.position.x = 2.
        message.pose.position.y = .15 if desired else 0.
        message.pose.position.z = 1.1 if desired else 1.
        message.pose.orientation.y = -math.sqrt(.5)
        message.pose.orientation.w = math.sqrt(.5)
        return message

    def receive_pair(self):
        self.node.receive('plane', self.target())
        self.node.receive('desired', self.target(desired=True))

    def latest(self):
        return json.loads(self.statuses[-1].data)

    def assert_cleared(self, reason=None):
        self.assertFalse(self.latest()['valid'])
        self.assertIsNone(self.latest()['hit'])
        self.assertEqual([m.action for m in self.markers[-1].markers], [Marker.DELETEALL])
        if reason is not None:
            self.assertEqual(self.latest()['reason'], reason)

    def test_pair_requires_same_measurement_stamp(self):
        self.node.receive('plane', self.target())
        self.node.receive('desired', self.target(stamp=self.sim_now + 10_000_000, desired=True))
        self.node.tick()
        self.assert_cleared()
        self.node.receive('plane', self.target(stamp=self.sim_now + 10_000_000))
        self.node.tick()
        self.assertTrue(self.latest()['valid'])
        self.assertEqual(self.latest()['source_stamp_ns'], self.sim_now + 10_000_000)

    def test_paused_ros_clock_still_expires_on_wall_clock(self):
        self.receive_pair()
        self.node.tick()
        self.assertTrue(self.latest()['valid'])
        self.wall.return_value = 10.5
        self.node.tick()
        self.assert_cleared('stale_target')

    def test_duplicate_messages_cannot_renew_wall_lifetime(self):
        self.receive_pair()
        self.wall.return_value = 10.4
        self.receive_pair()
        self.wall.return_value = 10.5
        self.node.tick()
        self.assert_cleared('stale_target')

    def test_ros_stamp_expiry_independent_of_wall_clock(self):
        self.receive_pair()
        self.sim_now += 500_000_000
        self.node.tick()
        self.assert_cleared('stale_target')

    def test_invalid_source_and_duplicate_cannot_resurrect_markers(self):
        self.receive_pair()
        self.node.tick()
        invalid = self.target()
        invalid.valid, invalid.reason = False, 'tag_lost'
        self.node.receive('plane', invalid)
        self.assert_cleared('tag_lost')
        self.receive_pair()
        self.node.tick()
        self.assert_cleared('tag_lost')
        self.sim_now += 50_000_000
        self.receive_pair()
        self.node.tick()
        self.assertTrue(self.latest()['valid'])

    def test_malformed_orientation_is_invalid_and_clears(self):
        plane = self.target()
        plane.pose.orientation.y = plane.pose.orientation.w = 0.
        self.node.receive('plane', plane)
        self.node.receive('desired', self.target(desired=True))
        self.node.tick()
        self.assert_cleared()

    def test_nonfinite_point_is_invalid_without_nan_json(self):
        desired = self.target(desired=True)
        desired.pose.position.z = math.nan
        self.node.receive('plane', self.target())
        self.node.receive('desired', desired)
        self.node.tick()
        self.assert_cleared('nonfinite_geometry')
        self.assertNotIn('NaN', self.statuses[-1].data)

    def test_stale_actual_light_transform_is_invalid(self):
        self.receive_pair()
        self.light_age = 300_000_000
        self.node.tick()
        self.assert_cleared('stale_light_transform')

    def test_marker_frames_finite_and_actual_spot_separate_from_requested(self):
        self.receive_pair()
        self.node.tick()
        status = self.latest()
        self.assertTrue(status['valid'])
        np.testing.assert_allclose(status['hit'], [2., 0., 1.])
        np.testing.assert_allclose(status['desired_point'], [2., .15, 1.1])
        self.assertGreater(status['position_error_m'], .18)
        markers = self.markers[-1].markers
        self.assertEqual([m.id for m in markers], list(range(8)))
        for marker in markers:
            self.assertEqual(marker.header.frame_id, 'odom')
            self.assertEqual(marker.ns, 'illumination')
            for p in [marker.pose.position] + list(marker.points):
                self.assertTrue(np.all(np.isfinite([p.x, p.y, p.z])))
        np.testing.assert_allclose([markers[4].pose.position.x, markers[4].pose.position.y,
                                    markers[4].pose.position.z], status['hit'])
        np.testing.assert_allclose([markers[5].pose.position.x, markers[5].pose.position.y,
                                    markers[5].pose.position.z], status['desired_point'])

    def test_clock_reset_discards_previous_epoch(self):
        self.receive_pair()
        self.node.tick()
        self.sim_now = 500_000_000
        self.node.tick()
        self.assert_cleared('clock_reset')
        self.receive_pair()
        self.node.tick()
        self.assertTrue(self.latest()['valid'])


if __name__ == '__main__':
    unittest.main()
