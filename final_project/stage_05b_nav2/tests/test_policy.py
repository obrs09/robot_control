import math
import unittest
from types import SimpleNamespace
from lighting_nav2_orbit.policy import policy_grid, path_valid, wrap, SIZE, ORIGIN, RESOLUTION
from lighting_nav2_orbit.coordinator import Nav2Orbit


def xy(r, degrees):
    a = math.radians(degrees)
    return (r*math.cos(a), r*math.sin(a))


class RegionTests(unittest.TestCase):
    def valid(self, points):
        return path_valid(points, 2., 3.2, math.radians(-35), math.radians(35))

    def test_normal_front_arc(self):
        self.assertTrue(self.valid([xy(2., a) for a in range(-30, 31)]))

    def test_outer_detour(self):
        self.assertTrue(self.valid([xy(2.8, a) for a in range(-30, 31)]))

    def test_back_side_is_rejected(self):
        self.assertFalse(self.valid([xy(2., a) for a in range(120, 151)]))

    def test_shortcut_through_target_is_rejected(self):
        self.assertFalse(self.valid([xy(2., -35), xy(2., 35)]))

    def test_boundary_crossing_is_rejected(self):
        self.assertFalse(self.valid([xy(2., 34), xy(2., 45)]))

    def test_unbounded_detour_is_rejected(self):
        self.assertFalse(self.valid([xy(3.5, -20), xy(3.5, 20)]))

    def test_nonfinite_and_empty_paths_fail_closed(self):
        for points in ([], [(1., 0.)], [(2., 0.), (float('nan'), 1.)]):
            self.assertFalse(self.valid(points))

    def test_grid_leaves_room_for_the_footprint(self):
        grid = policy_grid(2., 3.2, math.radians(-35), math.radians(35))
        def cost(x, y):
            return grid[int((y-ORIGIN)/RESOLUTION), int((x-ORIGIN)/RESOLUTION)]
        self.assertEqual(grid.shape, (SIZE, SIZE))
        self.assertLess(cost(2., 0.), 100)
        self.assertLess(cost(1.4, 0.), 100)  # padding for circular footprint
        self.assertEqual(cost(.5, 0.), 100)
        self.assertEqual(cost(-2., 0.), 100)
        self.assertEqual(cost(4., 0.), 100)


class OwnershipTests(unittest.TestCase):
    def test_late_plan_cannot_restart_cancelled_task(self):
        fake = SimpleNamespace(generation=4, active=False)
        future = SimpleNamespace(result=lambda: self.fail('Stale result must not be consumed'))
        Nav2Orbit.planned(fake, future, 3)

    def test_old_follow_result_cannot_finish_new_path(self):
        fake = SimpleNamespace(generation=4, follow_token=7, active=True)
        future = SimpleNamespace(result=lambda: self.fail('Superseded result must not be consumed'))
        Nav2Orbit.followed(fake, future, 4, 6)

    def test_cancellation_closes_motion_gate_before_action_ack(self):
        calls = []
        handle = SimpleNamespace(cancel_goal_async=lambda: calls.append(True))
        fake = SimpleNamespace(follow_ready=True, nav_at=12., plan_handle=handle, follow_handle=handle, plan_pending=True)
        Nav2Orbit.cancel_actions(fake)
        self.assertEqual(len(calls), 2)
        self.assertFalse(fake.follow_ready)
        self.assertEqual(fake.nav_at, 0.)
        self.assertIsNone(fake.follow_handle)


if __name__ == '__main__':
    unittest.main()
