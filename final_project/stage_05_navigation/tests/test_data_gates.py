"""Fault cases which must not turn stale/unknown data into permission."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from lighting_obstacle_guard.guard_node import ObstacleGuard
from lighting_orbit_control.orbit_node import OrbitController


class FreshnessTests(unittest.TestCase):
    def scan(self, sec=10):
        msg = LaserScan()
        msg.header.stamp.sec, msg.header.frame_id = sec, 'lidar_link'
        msg.angle_min, msg.angle_max = -math.pi, math.pi
        msg.angle_increment = 2*math.pi/719
        msg.range_min, msg.range_max = .1, 8.
        msg.ranges = [float('inf')]*720
        return msg

    def state(self):
        return SimpleNamespace(scan=None, scan_at=0., scan_error='', last_scan_stamp=-1)

    def test_duplicate_does_not_renew_freshness(self):
        state = self.state()
        with patch('lighting_obstacle_guard.guard_node.time.monotonic', return_value=100.):
            ObstacleGuard.receive_scan(state, self.scan())
        with patch('lighting_obstacle_guard.guard_node.time.monotonic', return_value=110.):
            ObstacleGuard.receive_scan(state, self.scan())
        self.assertEqual(state.scan_at, 100.)

    def test_out_of_order_scan_revokes_valid_data(self):
        state = self.state()
        ObstacleGuard.receive_scan(state, self.scan(10))
        ObstacleGuard.receive_scan(state, self.scan(9))
        self.assertIsNone(state.scan)
        self.assertEqual(state.scan_error, 'out_of_order_scan')

    def test_unknown_frame_is_not_used_as_clear_space(self):
        state, msg = self.state(), self.scan()
        msg.header.frame_id = 'unrelated_camera'
        ObstacleGuard.receive_scan(state, msg)
        self.assertIsNone(state.scan)

    def test_unknown_stopped_and_stale_permission_reject_orbit(self):
        for permission, received in [(False, 0.), (False, 10.), (True, 8.)]:
            state = SimpleNamespace(cfg={'require_clearance': True, 'input_timeout': .35},
                                    clearance=permission, clearance_at=received)
            with patch('lighting_orbit_control.orbit_node.time.monotonic', return_value=10.):
                self.assertEqual(OrbitController.inputs_reason(state), 'navigation_clearance_unavailable')

    def test_clear_signal_after_stop_does_not_resume_orbit(self):
        finished = []
        state = SimpleNamespace(cfg={'require_clearance': True}, active=True)
        def finish(status, reason):
            finished.append((status, reason))
            state.active = False
        state.finish = finish
        OrbitController.receive_clearance(state, Bool(data=False))
        OrbitController.receive_clearance(state, Bool(data=True))
        self.assertFalse(state.active)
        self.assertEqual(len(finished), 1)


if __name__ == '__main__':
    unittest.main()
