from pathlib import Path
import json
import sys
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]
for folder in ['src/lab7_competition','src/lab6_pick_place','src/lab6_pick_place/scripts','src/lab6_fk/scripts']:
    sys.path.insert(0,str(ROOT/folder))

from grasp_geometry import plan_vacuum
from lab7_competition.course import Course
from lab7_competition.localization import MapOdom
from lab7_competition.mission import BaseSample, Mission
from lab7_competition.navigation import FieldPlanner, Follower
from lab7_competition.receipt import PassageCounter
from lite6_fk import forward_kinematics, pose_values


class CompetitionTests(unittest.TestCase):
    def setUp(self):
        self.course=Course(ROOT/'src/lab7_competition/config/course.yaml')

    def test_fk_matches_recorded_lab6_example(self):
        xyz,rpy=pose_values(forward_kinematics([51.7,62.6,67.3,-23.9,-3.6,.9]))
        np.testing.assert_allclose(xyz,[.17941775,.22970656,.05475097],atol=1e-7)
        np.testing.assert_allclose(rpy,[178.20437526,-7.92337591,74.88431101],atol=1e-6)

    def test_grasp_height_independent_from_tube(self):
        st=dict(self.course.stations['a'],place_z_mode='chute_tcp')
        p=np.array([.20,.02,.030])
        drop=np.array(st['chute_tcp_m'])
        for source,z in [('fixed',.0175),('cube_height',.017),('camera',.027)]:
            st['grasp_z_source']=source
            steps,_=plan_vacuum(p,drop,Rotation.from_euler('xyz',st['tcp_rpy_rad']),st)
            points={s.name:s.target.xyz for s in steps if s.target}
            self.assertAlmostEqual(points['descend_to_cube'][2],z)
            np.testing.assert_allclose(points['at_release'],drop)
            np.testing.assert_allclose(points['clear_camera_view'],st['observation_tcp_m'])
        with self.assertRaises(ValueError):
            plan_vacuum(p+np.array([0,0,.2]),drop,Rotation.identity(),st)

    def test_locator_corrects_at_capture_time(self):
        c=self.course
        c.mobile['base_from_camera']=[0,0,0,0,0,0,1]
        c.mobile['tag_world_poses']={'1':[1,0,0,0,0,0,1]}
        c.start=np.zeros(3)
        loc=MapOdom(c)
        loc.update(100_000_000,8,2,0)
        obs=np.eye(4)
        obs[0,3]=.9
        loc.observe(200_000_000,'1',obs)
        answer=loc.update(300_000_000,8.26,2,0)
        # Capture at .13 odom, .10 visually: apply -.03 to the current .26.
        np.testing.assert_allclose(answer,[.23,0,0],atol=1e-8)

    def test_finish_segment_and_direction(self):
        c=self.course
        self.assertTrue(c.crossed(np.array([4,2.4]),np.array([4,2.55])))
        self.assertFalse(c.crossed(np.array([4,2.55]),np.array([4,2.4])))
        self.assertFalse(c.crossed(np.array([.3,2.4]),np.array([.3,2.55])))

    def test_bumper_lease_drops_and_action_cancels_on_displacement(self):
        class IO:
            def __init__(self):
                self.velocity=None
                self.canceled=False
            def base(self):
                return BaseSample(np.array([2.,2.,0.]),True,8.)
            def drive(self,*cmd):
                self.velocity=cmd
            def cancel(self):
                self.canceled=True
        io=IO()
        m=Mission(self.course,io)
        m.phase,m.station='TRANSFER','a'
        m.follower.goal=self.course.stations['a']['dock_pose']
        m.tick(8.)
        self.assertEqual(m.phase,'ABORTED')
        self.assertTrue(io.canceled)
        self.assertEqual(io.velocity,(0.,0.,False))

    def test_receipt_camera_rearms_only_after_clear(self):
        c=PassageCounter(.12,.40,2)
        values=[c.observe(x) for x in [.8,.8,.0,.0,.8,.8,.8,.0,.0,.0,.8,.8,.0,.0]]
        self.assertEqual(values,[None,None,None,0,0,0,0,0,1,1,1,1,1,2])

    def test_custom_map_corner_regression(self):
        c=Course(ROOT/'runs/alternate/course.yaml')
        p=FieldPlanner(c)
        f=Follower(p,c.mobile)
        pose=c.stations['b']['dock_pose'].copy()
        f.set_goal(pose,c.stations['a']['dock_pose'])
        for _ in range(3600):
            v,w,arrived=f.velocity(pose)
            if arrived:
                break
            pose+=.05*np.array([v*np.cos(pose[2]),v*np.sin(pose[2]),w])
        else:
            self.fail('Follower stalled at an inflated corner')

    def test_recorded_physical_evidence(self):
        for scenario,names,total in [('competition','abc',12),('alternate','bac',12),('penalty','abc',8)]:
            run=ROOT/'runs'/scenario
            result=json.loads((run/'result.json').read_text())
            events=json.loads((run/'events.json').read_text())
            self.assertEqual(result['status'],'FINISHED')
            self.assertEqual(''.join(e['station'] for e in events if e['event']=='docked'),names)
            finish=next(e for e in events if e['event']=='crossed_finish_line')
            self.assertEqual(finish['received'],total)
            self.assertEqual(finish['penalty_s'],(12-total)*30)
            self.assertEqual(len(set(result['cargo_at_end'])),total)
            self.assertEqual(result['wall_contacts'],[])
            trace=np.load(run/'trace.npz')
            i=int(np.argmin(abs(trace['time']-finish['t'])))
            self.assertEqual(int(trace['cargo'][i]),total)
        for case,reason in [('miss','No receiving evidence'),('estop','E-stop')]:
            result=json.loads((ROOT/'runs'/case/'result.json').read_text())
            self.assertEqual(result['status'],'ABORTED')
            self.assertIn(reason,result['reason'])
            self.assertEqual(sum(result['confirmed'].values()),0)


if __name__=='__main__':
    unittest.main()
