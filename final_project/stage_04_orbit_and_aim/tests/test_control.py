import math
import os
import time
import unittest
from unittest.mock import Mock
import numpy as np
os.environ['ROS_DOMAIN_ID'] = '85'
import rclpy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from lighting_aim_interfaces.msg import AimCommand
from lighting_aim_interfaces.srv import MoveMast, MoveLift
from lighting_aim_control.kinematics import look_at, move_point, pointing_error
from lighting_mast_manager.limits import limited_step
from lighting_mast_manager.manager_node import MastManager, JOINTS


class GeometryTests(unittest.TestCase):
    def solve(self, target):
        return look_at(target, [0., 0., 1.], [-2.6, 2.6], [-.8, .8])

    def test_pan_tilt_signs(self):
        solution = self.solve([3., 3., 1.+math.sqrt(18)])
        self.assertAlmostEqual(solution.pan, math.pi/4)
        self.assertAlmostEqual(solution.tilt, math.pi/4)
        self.assertFalse(solution.limited)

    def test_limits_flag(self):
        self.assertTrue(self.solve([-3., .01, 1.]).limited)
        self.assertEqual(self.solve([.4, 0., 4.]).tilt, .8)

    def test_near_nonfinite_singularity_rejected(self):
        for target in ([0., 0., 1.1], [0., 0., 3.], [math.nan, 1., 1.]):
            with self.subTest(target=target), self.assertRaises(ValueError):
                self.solve(target)

    def test_light_axis_offset(self):
        transform = np.eye(4)
        transform[:3, 3] = [.156, 0., 1.]
        self.assertAlmostEqual(pointing_error(transform, [3., 0., 1.]), 0.)
        # The camera is below the light: centering its image is not the same ray.
        self.assertGreater(pointing_error(transform, [3., 0., .915]), .02)

    def test_delayed_image_motion_compensation(self):
        at_image = np.eye(4)
        at_image[0, 3] = .5
        current = np.array([[0., -1., 0., 1.], [1., 0., 0., 0.],
                            [0., 0., 1., 0.], [0., 0., 0., 1.]])
        observed = [2.5, .6, 1.25]
        fixed = move_point(at_image, observed)
        compensated = move_point(np.linalg.inv(current), fixed)
        np.testing.assert_allclose(compensated, [.6, -2., 1.25])
        self.assertGreater(np.linalg.norm(compensated-np.array(observed)), 2.)

    def test_speed_bound_and_no_overshoot(self):
        actual = limited_step([.1, 0., 0.], [.1, 3., -.01], [.15, .75, .55], .12)
        np.testing.assert_allclose(actual, [.1, .09, -.01])

    def test_nonfinite_motion_rejected(self):
        with self.assertRaises(ValueError):
            limited_step([0.], [math.nan], [.5], .12)


class ManagerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=[])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = MastManager()
        self.now = 10.
        self.node.get_clock = Mock()
        self.node.get_clock.return_value.now.side_effect = lambda: Time(seconds=self.now)
        self.node.last_ros_time = int(self.now*1e9)
        self.node.mode_since = int(self.now*1e9)
        self.node.trajectory = Mock()
        self.node.receive_joints(JointState(name=JOINTS, position=[.1, .2, .05]))
        self.node.receive_stop(Bool(data=False))

    def tearDown(self):
        self.node.destroy_node()

    def enable(self):
        return self.node.set_enabled(SetBool.Request(data=True), SetBool.Response())

    def command(self):
        command = AimCommand()
        command.header.frame_id = 'base_link'
        command.header.stamp = Time(seconds=self.now).to_msg()
        command.target_stamp = command.header.stamp
        command.valid = True
        command.pan_rad, command.tilt_rad = .5, .2
        self.node.receive_command(command)
        return command

    def test_auto_tracks_and_holds_lift(self):
        self.assertTrue(self.enable().success)
        self.command()
        self.node.tick()
        self.assertEqual(self.node.state, 'auto_tracking')
        positions, duration, final_stop = self.node.trajectory.call_args.args
        self.assertEqual(positions[0], .1)
        self.assertLessEqual(positions[1]-.2, .0900001)
        self.assertLessEqual(duration, .12)
        self.assertFalse(final_stop)

    def test_lost_target_holds_once(self):
        self.enable()
        command = self.command()
        command.valid, command.reason = False, 'target_not_found'
        self.node.tick()
        self.node.tick()
        self.assertEqual(self.node.state, 'auto_hold')
        self.assertEqual(self.node.trajectory.call_count, 1)

    def test_replacement_continues_despite_feedback_lag(self):
        self.enable()
        self.command()
        self.node.tick()
        self.now += .05
        self.command()
        self.node.tick()
        # A slow physical joint must not reset each new trajectory to .2 rad.
        start = self.node.trajectory.call_args.kwargs['start_positions']
        self.assertAlmostEqual(start[1], .2+.75*.05)
        self.assertLessEqual(start[1]-.2, .75*.25)

    def test_stale_and_invalid_commands_hold(self):
        for kind in ('wall_timeout', 'old_target', 'wrong_frame', 'nan', 'joint_limit'):
            with self.subTest(kind=kind):
                self.enable()
                command = self.command()
                if kind == 'wall_timeout':
                    self.node.command_at = time.monotonic()-1
                elif kind == 'old_target':
                    command.target_stamp = Time(seconds=8.).to_msg()
                elif kind == 'wrong_frame':
                    command.header.frame_id = 'camera_link'
                elif kind == 'nan':
                    command.pan_rad = math.nan
                else:
                    command.pan_rad = 4.
                self.node.tick()
                self.assertEqual(self.node.state, 'auto_hold')

    def test_emergency_reset_requires_explicit_enable(self):
        self.enable()
        self.command()
        self.node.receive_stop(Bool(data=True))
        self.assertEqual(self.node.mode, 'manual')
        self.assertFalse(self.enable().success)
        self.node.receive_stop(Bool(data=False))
        self.node.tick()
        self.assertEqual(self.node.mode, 'manual')
        self.assertTrue(self.enable().success)

    def test_manual_only_finite_horizon_and_feedback_timeout(self):
        request = MoveMast.Request(set_pan=True, pan_rad=1., duration_sec=6.)
        response = self.node.move_manual(request, MoveMast.Response())
        self.assertTrue(response.accepted)
        self.assertFalse(self.enable().success)
        self.node.tick()
        self.assertLessEqual(self.node.trajectory.call_args.args[1], .12)
        self.node.feedback_at = time.monotonic()-1.
        self.node.tick()
        self.assertIsNone(self.node.goal)
        self.assertTrue(self.node.request_complete)
        self.assertFalse(self.node.request_success)
        self.assertEqual(self.node.state, 'feedback_timeout')

    def test_manual_invalid_and_auto_mode_rejected(self):
        self.assertFalse(self.node.move_manual(MoveMast.Request(set_lift=True, lift_m=9.,
                            duration_sec=2.), MoveMast.Response()).accepted)
        self.enable()
        self.assertFalse(self.node.move_manual(MoveMast.Request(set_pan=True, pan_rad=.3,
                            duration_sec=2.), MoveMast.Response()).accepted)

    def test_clock_reset_disables_auto(self):
        self.enable()
        self.command()
        self.now = 2.
        self.node.tick()
        self.assertEqual(self.node.mode, 'manual')
        self.assertIsNone(self.node.command)

    def start_lift(self, height=.3, duration=3.):
        self.enable()
        self.command()
        return self.node.move_lift(MoveLift.Request(lift_m=height, duration_sec=duration), MoveLift.Response())

    def test_lift_reference_changes_without_disabling_pan_tilt(self):
        self.assertTrue(self.start_lift().accepted)
        self.now += .5
        self.command()
        self.node.tick()
        positions = self.node.trajectory.call_args.args[0]
        self.assertGreater(positions[0], .1)
        self.assertGreater(positions[1], .2)
        self.assertGreater(positions[2], .05)
        self.assertEqual(self.node.mode, 'auto')
        self.assertIsNone(self.node.goal)

    def test_lift_completion_keeps_new_height(self):
        response = self.start_lift()
        self.now += response.duration_sec+.1
        self.node.receive_joints(JointState(name=JOINTS, position=[.3, .2, .05]))
        self.command()
        self.node.tick()
        self.assertIsNone(self.node.lift_goal)
        self.assertTrue(self.node.request_complete and self.node.request_success)
        self.assertEqual(self.node.lift_hold, .3)
        self.assertEqual(self.node.mode, 'auto')

    def test_lift_duration_respects_speed_limit(self):
        response = self.start_lift(.35, .01)
        self.assertTrue(response.accepted)
        self.assertGreaterEqual(response.duration_sec, 1.6*.25/.15-.0001)

    def test_lift_rejects_invalid_height_and_duration(self):
        self.enable()
        self.command()
        for height, duration in [(-.01, 2.), (.36, 2.), (math.nan, 2.), (.2, 0.), (.2, math.inf)]:
            with self.subTest(height=height, duration=duration):
                response = self.node.move_lift(MoveLift.Request(lift_m=height, duration_sec=duration), MoveLift.Response())
                self.assertFalse(response.accepted)
                self.assertEqual(self.node.mode, 'auto')

    def test_lift_rejects_manual_stale_missing_and_limited_target(self):
        request = MoveLift.Request(lift_m=.3, duration_sec=3.)
        self.assertFalse(self.node.move_lift(request, MoveLift.Response()).accepted)
        self.enable()
        for kind in ('missing', 'stale', 'invalid', 'limited'):
            with self.subTest(kind=kind):
                command = self.command()
                if kind == 'missing':
                    self.node.command = None
                elif kind == 'stale':
                    self.node.command_at = time.monotonic()-1.
                elif kind == 'invalid':
                    command.valid = False
                else:
                    command.limited = True
                self.assertFalse(self.node.move_lift(request, MoveLift.Response()).accepted)

    def test_lift_rejects_overlapping_request(self):
        self.assertTrue(self.start_lift().accepted)
        original = self.node.request_id
        response = self.node.move_lift(MoveLift.Request(lift_m=.2, duration_sec=2.), MoveLift.Response())
        self.assertFalse(response.accepted)
        self.assertEqual(self.node.request_id, original)

    def test_lift_target_loss_aborts_without_resuming_old_height(self):
        self.start_lift()
        command = self.command()
        command.valid, command.reason = False, 'target_not_found'
        self.node.tick()
        self.assertIsNone(self.node.lift_goal)
        self.assertTrue(self.node.request_complete)
        self.assertFalse(self.node.request_success)
        self.assertEqual(self.node.state, 'auto_hold')
        self.node.receive_joints(JointState(name=JOINTS, position=[.12, .2, .05]))
        self.command()
        self.node.tick()
        self.assertEqual(self.node.lift_hold, .12)
        self.assertIn('target_not_found', self.node.request_message)

    def test_lift_feedback_loss_aborts(self):
        self.start_lift()
        self.node.feedback_at = time.monotonic()-1.
        self.node.tick()
        self.assertIsNone(self.node.lift_goal)
        self.assertFalse(self.node.request_success)
        self.assertEqual(self.node.state, 'feedback_timeout')

    def test_lift_emergency_and_manual_switch_abort(self):
        self.start_lift()
        self.node.receive_stop(Bool(data=True))
        self.assertIsNone(self.node.lift_goal)
        self.assertFalse(self.node.request_success)
        self.node.receive_stop(Bool(data=False))
        self.assertEqual(self.node.mode, 'manual')
        self.start_lift()
        self.node.set_enabled(SetBool.Request(data=False), SetBool.Response())
        self.assertIsNone(self.node.lift_goal)
        self.assertFalse(self.node.request_success)

    def test_lift_joint_limit_aborts(self):
        self.start_lift()
        self.command().limited = True
        self.node.tick()
        self.assertIsNone(self.node.lift_goal)
        self.assertFalse(self.node.request_success)
        self.assertEqual(self.node.lift_hold, .1)

    def test_lift_short_data_gap_holds_then_replans_from_feedback(self):
        self.start_lift()
        self.node.receive_joints(JointState(name=JOINTS, position=[.12, .2, .05]))
        command = self.command()
        command.valid, command.reason = False, 'stale_target'
        self.node.tick()
        self.assertIsNotNone(self.node.lift_goal)
        self.assertIsNotNone(self.node.lift_paused_at)
        self.assertTrue(self.node.trajectory.call_args.args[2])
        self.now += .1
        self.command()
        self.node.tick()
        self.assertIsNone(self.node.lift_paused_at)
        self.assertEqual(self.node.lift_goal[2], .12)
        self.assertEqual(self.node.trajectory.call_args.kwargs['start_positions'][0], .12)
        self.assertFalse(self.node.request_complete)

    def test_lift_sustained_data_gap_aborts(self):
        self.start_lift()
        command = self.command()
        command.valid, command.reason = False, 'stale_target'
        self.node.tick()
        self.node.lift_paused_at = time.monotonic()-self.node.cfg['lift_resume_grace']-.1
        self.node.tick()
        self.assertIsNone(self.node.lift_goal)
        self.assertTrue(self.node.request_complete)
        self.assertFalse(self.node.request_success)

    def test_actual_target_loss_during_data_gap_aborts_immediately(self):
        self.start_lift()
        command = self.command()
        command.valid, command.reason = False, 'stale_target'
        self.node.tick()
        command.reason = 'target_not_found'
        self.node.tick()
        self.assertIsNone(self.node.lift_goal)
        self.assertFalse(self.node.request_success)

    def test_upstream_timeout_does_not_reset_recovery_deadline(self):
        self.start_lift()
        command = self.command()
        command.valid, command.reason = False, 'stale_target'
        self.node.tick()
        original = self.node.lift_paused_at
        for reason in ('image_timeout', 'stale_image', 'transform_timeout'):
            command.reason = reason
            self.node.tick()
            self.assertIsNotNone(self.node.lift_goal)
            self.assertEqual(self.node.lift_paused_at, original)
        self.node.lift_paused_at -= self.node.cfg['lift_resume_grace']+.1
        self.node.tick()
        self.assertIsNone(self.node.lift_goal)


if __name__ == '__main__':
    unittest.main()

