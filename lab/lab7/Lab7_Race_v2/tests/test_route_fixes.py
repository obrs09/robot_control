"""Replay an early cross-track jump without ROS or hardware."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/lab7_competition'))
import yaml
from lab7_competition.course import Course, field_tag_poses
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

    def test_field_ids_and_old_export(self):
        g=yaml.safe_load((ROOT/'maze_model/map_geometry.yaml').read_bytes())
        poses=field_tag_poses(g,{})
        self.assertEqual(poses['4'][:2],[-3.022,1.16792])
        self.assertEqual(poses['1'][:2],[-2.7173,1.502])
        for course in (self.course,Course(ROOT/'race_v2.yaml',base_only=True,straight_test=True)):
            self.assertEqual([s.value for s in course.route.legs[0] if s.number==5 and s.kind=='wait_tag'],['4'])
        panels=g['tag_wall_centers']
        if panels[1]['wall']!='west_outer':
            panels[1],panels[4]=panels[4],panels[1]
        g['nominal_tag_world_poses']=poses.copy()
        self.assertEqual(field_tag_poses(g,{}),poses)  # Already edited by hand.
        old=g['nominal_tag_world_poses']
        old['1'],old['4']=old['4'],old['1']
        self.assertEqual(field_tag_poses(g,{}),poses)
        self.assertEqual(field_tag_poses(g,{'1':'4','4':'1'}),poses)

    def test_checkpoint_centre_requires_agreement(self):
        self.course.mobile['straight_test']=True
        self.course.start=np.array([-1.72,1.24,math.pi])
        loc=MapOdom(self.course)
        loc.update(0,0.,0.,0.)
        loc.set_checkpoint('4',0)
        base=np.diag([-1.,-1.,1.,1.])
        base[:2,3]=[-1.73,1.24]
        obs=inverse(base@loc.camera)@loc.tags['4']
        obs[:3,:3]=obs[:3,:3]@np.diag([-1.,1.,-1.])
        for n in range(1,7):
            t=n*100_000_000
            measured=obs.copy()
            if n<=3:
                measured[2,3]+=.25
            loc.observe(t,'4',measured)
            pose=loc.update(t,0.,0.,0.,stationary=True)
            if n<6:
                self.assertNotIn('4',loc.accepted_stamps)
        self.assertEqual(loc.tag_checks['4']['method'],'centre_range_wheel_heading')
        self.assertEqual(loc.accepted_stamps['4'],t)
        np.testing.assert_allclose(pose[:2],[-1.73,1.24],atol=1e-6)

    def test_reported_tag_centres_relative_tracking(self):
        for tag,start,xyz in [('3',[0.,.08,math.pi/2],[-.0079,-.2584,3.5026]),
                              ('4',[-1.722858,1.239908,-3.140334],[-.0892,-.1155,1.5834])]:
            self.course.start=np.array(start)
            self.course.mobile['straight_test']=True
            loc=MapOdom(self.course)
            loc.set_checkpoint(tag,0)
            # The screenshot gives one xyz sample, not a sequence of rotations.
            # Perturb its centre slightly and use synthetic independent timestamps.
            obs=np.eye(4)
            obs[:3,3]=xyz
            for n in range(1,4):
                t=n*220_000_000
                msg=obs.copy()
                msg[2,3]+=.001*(n-2)
                loc.observe(t,tag,msg)
                loc.observe(t,tag,msg)
                pose=loc.update(t,0.,0.,0.,True)
                if n<3:
                    self.assertIsNone(loc.relative_tag)
                np.testing.assert_allclose(pose,start,atol=1.e-7)
            self.assertFalse(loc.relative_tag['tracking'])
            self.assertEqual(loc.tag_checks[tag]['result'],'relative_reference')
            self.assertNotIn(tag,loc.accepted_stamps)
            self.assertAlmostEqual(loc.relative_tag['bias_deg'],4.50 if tag=='3' else 3.89,places=1)
            loc.set_checkpoint(None)
            for n in range(4,11):
                t=n*220_000_000
                msg=obs.copy()
                msg[:3,3]*=1.-.13/(loc.reference[2]*np.linalg.norm((loc.camera[:3,:3]@obs[:3,3])[:2]))
                loc.observe(t,tag,msg)
                pose=loc.update(t,.10,0.,0.)
            self.assertTrue(loc.relative_tag['tracking'])
            self.assertGreater(loc.relative_tag['along_m'],0.)
            self.assertLessEqual(loc.relative_tag['along_m'],.02)
            self.assertNotIn(tag,loc.accepted_stamps)
            loc.clear_reference()
            self.assertIsNone(loc.relative_tag)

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
