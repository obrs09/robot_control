"""Replay an early cross-track jump without ROS or hardware."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/lab7_competition'))
from lab7_competition.course import Course
from lab7_competition.lab5_math import inverse
from lab7_competition.localization import MapOdom
from lab7_competition.mission import BaseSample
from lab7_competition.navigation import CircularFieldClearance
from lab7_competition.route import RouteFollower


class StartLaneTests(unittest.TestCase):
    def setUp(self):
        self.course = Course(ROOT/'race_v2.yaml', base_only=True)
        self.loc = MapOdom(self.course)
        self.loc.update(0, 0., 0., 0.)
        self.driver = RouteFollower(CircularFieldClearance(self.course), self.course.mobile)
        self.driver.begin([self.course.route.legs[0][1]], 0.)

    def frame(self, n, offset, copies=1):
        y = .05*n
        world = np.array([[0., -1., 0., offset], [1., 0., 0., y],
                          [0., 0., 1., 0.], [0., 0., 0., 1.]])
        obs = inverse(world @ self.loc.camera) @ self.loc.tags['3']
        for _ in range(copies):
            self.loc.observe(n*200_000_000, '3', obs)
        return self.loc.update(n*200_000_000, y, 0., 0.)

    def drive(self, pose):
        return self.driver.command(BaseSample(pose, False, .6), .6, lambda *a, **kw: None)

    def test_single_jump_and_duplicate_tf(self):
        pose = self.frame(3, .05, copies=3)
        self.assertGreater(self.drive(pose)[0], 0.)
        self.assertNotIn('3', self.loc.accepted_stamps)
        np.testing.assert_allclose(pose, [0, .15, math.pi/2], atol=1e-8)

    def test_consistent_moving_fixes(self):
        self.frame(1, .05)
        self.frame(2, .008)
        self.frame(3, .010)
        self.assertNotIn('3', self.loc.accepted_stamps)
        pose = self.frame(4, .012)
        self.assertEqual(self.loc.accepted_stamps['3'], 800_000_000)
        np.testing.assert_allclose(pose, [.01, .20, math.pi/2], atol=1.e-8)

    def test_real_odometry_drift_still_stops(self):
        pose = self.loc.update(600_000_000, .15, -.05, 0.)
        with self.assertRaisesRegex(RuntimeError, 'no clear path.*clearance=0.202'):
            self.drive(pose)

    def test_confirmed_conflict_still_stops(self):
        for i in (1, 2, 3):
            pose = self.frame(i, .05)
        with self.assertRaisesRegex(RuntimeError, 'no clear path'):
            self.drive(pose)

    def test_skipped_start_ramps_up(self):
        leg = self.course.route.legs[0]
        leg[0].tag_required = False
        leg[0].tag_timeout_s = 4.
        self.driver.begin(leg, 0.)
        events = []
        def record(t, name, **fields):
            events.append(name)
        for t in (0., 4.1):
            self.driver.command(BaseSample(self.course.start, True, t), t, record)
        self.assertIn('route_tag_skipped', events)
        speed, _, _ = self.driver.command(BaseSample(self.course.start, True, 4.2), 4.2, record)
        self.assertAlmostEqual(speed, .12)
        moved = np.array([0., .5, math.pi/2])
        speed, _, _ = self.driver.command(BaseSample(moved, False, 7.), 7., record)
        self.assertAlmostEqual(speed, self.course.mobile['max_linear_m_s'])
