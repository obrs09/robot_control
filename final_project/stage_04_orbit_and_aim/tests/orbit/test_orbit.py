"""Control stability, sector geometry and manual arbitration checks."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch
from lighting_orbit_control.polar import (
    wrap, validate_request, check_front_arc, radial_entry, circle_command)
from lighting_orbit_control.base_mux import BaseMux


class PolarTests(unittest.TestCase):
    def test_closed_loop_converges_from_inside_and_outside_in_both_directions(self):
        for direction in (-1, 1):
            for initial_radius in (1.6, 2.4):
                x, y, yaw = -initial_radius, 0., -direction*math.pi/2
                for _ in range(3000):
                    tx = -math.cos(yaw)*x-math.sin(yaw)*y
                    ty = math.sin(yaw)*x-math.cos(yaw)*y
                    cmd = circle_command(tx, ty, 2., .15, direction)
                    x += cmd.linear*math.cos(yaw)*.02
                    y += cmd.linear*math.sin(yaw)*.02
                    yaw += cmd.angular*.02
                self.assertLess(abs(math.hypot(x, y)-2.), .015)
                self.assertLess(abs(wrap(math.atan2(ty, tx)-direction*math.pi/2)), .015)

    def test_radial_entry_faces_target_without_unnecessary_turnaround(self):
        for initial_radius in (1.6, 3.1):
            x, y, yaw = -initial_radius, 0., math.pi/2
            for _ in range(2500):
                tx = -math.cos(yaw)*x-math.sin(yaw)*y
                ty = math.sin(yaw)*x-math.cos(yaw)*y
                cmd = radial_entry(tx, ty, 2.)
                x += cmd.linear*math.cos(yaw)*.02
                y += cmd.linear*math.sin(yaw)*.02
                yaw += cmd.angular*.02
            self.assertLess(abs(math.hypot(x, y)-2.), .01)
            self.assertLess(abs(cmd.bearing_error), .01)

    def test_alignment_does_not_translate(self):
        for direction in (-1, 1):
            cmd = circle_command(2., 0., 2., .15, direction, align=True)
            self.assertEqual(cmd.linear, 0.)
            self.assertLess(cmd.angular*direction, 0.)

    def test_invalid_requests_are_rejected(self):
        for args in [(float('nan'), .15, .3, 1), (2., float('inf'), .3, 1),
                     (2., .15, float('nan'), 1), (1., .15, .3, 1),
                     (2., .5, .3, 1), (2., .15, 2*math.pi, 1), (2., .15, .3, 0)]:
            with self.assertRaises(ValueError):
                validate_request(*args)

    def test_sector_checks_path_not_wrapped_endpoint(self):
        with self.assertRaises(ValueError):
            check_front_arc(.5, 2*math.pi, 1, .8)
        with self.assertRaises(ValueError):
            check_front_arc(.5, .5, 1, .8)
        check_front_arc(.5, .5, -1, .8)

    def test_circle_speed_and_turn_limits(self):
        for beta in (-3., -1., 0., 1., 3.):
            cmd = circle_command(2*math.cos(beta), 2*math.sin(beta), 2., .15, 1)
            self.assertLessEqual(cmd.linear, .15)
            self.assertGreaterEqual(cmd.linear, 0.)
            self.assertLessEqual(abs(cmd.angular), .25)


class ManualTests(unittest.TestCase):
    def test_takeover_event_and_motion_can_arrive_in_either_order(self):
        import time
        from geometry_msgs.msg import Twist
        from std_msgs.msg import Bool
        from lighting_orbit_control.orbit_node import OrbitController
        for event_first in (True, False):
            fake = SimpleNamespace(active=True, mux=BaseMux())
            def finish(state, reason):
                fake.active = False
                fake.mux.clear()
            fake.finish = finish
            command = Twist()
            command.linear.x = .18
            event = lambda: OrbitController.receive_takeover(fake, Bool(data=True))
            motion = lambda: OrbitController.receive_manual(fake, command)
            for callback in ([event, motion] if event_first else [motion, event]):
                callback()
            self.assertFalse(fake.active)
            self.assertEqual(fake.mux.output(time.monotonic(), True), (.18, 0.))

    def test_idle_zero_does_not_take_over(self):
        mux = BaseMux()
        self.assertFalse(mux.receive(0., 0., 10.))

    def test_movement_takes_over_and_times_out(self):
        mux = BaseMux()
        self.assertTrue(mux.receive(.18, 0., 10.))
        self.assertEqual(mux.output(10.1, True), (.18, 0.))
        self.assertEqual(mux.output(10.3, True), (0., 0.))

    def test_stop_gate_and_reset_clear_old_input(self):
        mux = BaseMux()
        mux.receive(.18, 0., 10.)
        self.assertEqual(mux.output(10.1, False), (0., 0.))
        mux.clear()
        self.assertEqual(mux.output(10.1, True), (0., 0.))

    def test_nonfinite_manual_input_cancels_and_clears(self):
        mux = BaseMux()
        mux.receive(.18, 0., 10.)
        self.assertTrue(mux.receive(float('nan'), 0., 10.1))
        self.assertEqual(mux.output(10.2, True), (0., 0.))


class HoldTests(unittest.TestCase):
    def fake_controller(self):
        from lighting_orbit_control.orbit_node import OrbitController
        fake = SimpleNamespace(active=True, complete=False, success=False,
            state='orbiting', reason='tracking', paused_at=None, resume_state=None,
            cfg={'input_timeout': .35, 'input_resume_grace': .6},
            last_tick_wall=0., last_clock=0, mux=BaseMux(), stopped=False)
        fake.commands = []
        fake.output = SimpleNamespace(publish=lambda msg: fake.commands.append((msg.linear.x, msg.angular.z)))
        fake.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=0))
        fake.publish_status = lambda v, w: None
        fake.finish = lambda state, reason: OrbitController.finish(fake, state, reason)
        return fake

    def tick(self, fake, wall):
        from lighting_orbit_control.orbit_node import OrbitController
        with patch('lighting_orbit_control.orbit_node.time.monotonic', return_value=wall):
            OrbitController.tick(fake)

    def test_repeated_tf_failures_do_not_extend_grace(self):
        from tf2_ros import TransformException
        fake = self.fake_controller()
        def unavailable():
            raise TransformException('image-time TF unavailable')
        fake.autonomous_command = unavailable
        for t in (0., .1, .2, .3, .4, .5, .6, .7):
            self.tick(fake, t)
        self.assertFalse(fake.active)
        self.assertEqual(fake.state, 'stopped')
        self.assertTrue(all(cmd == (0., 0.) for cmd in fake.commands))

    def test_brief_gap_holds_then_resumes_with_valid_command(self):
        fake = self.fake_controller()
        def unavailable():
            raise ValueError('stale_target')
        fake.autonomous_command = unavailable
        self.tick(fake, .1)
        self.assertEqual(fake.state, 'waiting_input')
        self.assertEqual(fake.commands[-1], (0., 0.))
        fake.autonomous_command = lambda: (.1, .05)
        self.tick(fake, .2)
        self.assertTrue(fake.active)
        self.assertEqual(fake.state, 'orbiting')
        self.assertIsNone(fake.paused_at)
        self.assertEqual(fake.commands[-1], (.1, .05))

    def test_explicit_no_tag_does_not_use_delay_grace(self):
        fake = self.fake_controller()
        def unavailable():
            raise ValueError('target_not_found')
        fake.autonomous_command = unavailable
        self.tick(fake, .1)
        self.assertFalse(fake.active)
        self.assertEqual(fake.reason, 'target_not_found')


if __name__ == '__main__':
    unittest.main()
