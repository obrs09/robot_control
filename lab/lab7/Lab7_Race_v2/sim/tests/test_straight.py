"""Offline regressions for the wheel-distance test and its deployment."""
import io
import math
from pathlib import Path
import runpy
import sys
import tarfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
for part in ('', 'src/lab7_competition', 'src/lab6_pick_place'):
    sys.path.insert(0, str(ROOT / part))
import run_lab7
from lab7_competition.course import Course
from lab7_competition.mission import BaseSample, Mission
from lab7_competition.route import RouteFollower, Step


class StraightTest(unittest.TestCase):
    def test_deployed_route_only(self):
        for profile in ('my_route.yaml', 'race_v2.yaml'):
            old = (ROOT / 'my_route.yaml').read_bytes()
            _, files = run_lab7.project_inputs(ROOT, NS(base_only=True, base='pi@rover'), profile)
            _, cfg = run_lab7.make_bundle(ROOT, files, split=True, straight_profile=profile)
            with tarfile.open(fileobj=io.BytesIO(cfg)) as bundle:
                route = yaml.safe_load(bundle.extractfile('my_route.yaml'))
            self.assertTrue(route['mobile']['straight_test'])
            self.assertEqual(route['route'], yaml.safe_load(old)['route'])
            self.assertEqual(old, (ROOT / 'my_route.yaml').read_bytes())
            course = Course(ROOT / profile, base_only=True, straight_test=True)
            self.assertFalse(course.mobile['corner_cut_m'])
            self.assertFalse(any(s.kind=='drive_path' for leg in course.route.legs for s in leg))
            with self.assertRaises(ValueError):
                Course(ROOT / profile, straight_test=True)

    def setUp(self):
        self.field = Mock()
        self.field.clear.return_value = True
        self.f = RouteFollower(self.field, dict(straight_test=True, max_linear_m_s=.15,
                              max_angular_rad_s=.7, dock_yaw_tol_deg=4, route_xy_tol_m=.008))
        self.f.begin([Step(1,'forward_m',1.,np.zeros(3),np.array([1.,0,0])),
                      Step(2,'turn_deg',90.,np.array([1.,0,0]),np.array([1.,0,math.pi/2]))],0.)
        self.events = []

    def tick(self,t,x,y=0.,yaw=0.,still=False):
        # A lateral map offset must never make the controller chase the endpoint.
        s = BaseSample(np.array([x,y+.02,yaw]),still,t,{},np.array([x,y,yaw]))
        return self.f.command(s,t,lambda now,event,**kw:self.events.append((event,kw)))

    def test_fix_and_cross_track_do_not_cause_early_turn(self):
        self.tick(0.,0.)
        for x in (.85,.95,.99):
            v,w,_ = self.tick(x,x,.02)
            self.assertGreater(v,0.)
            self.assertGreaterEqual(w,-.45)
            self.assertLess(w,0.)
        self.assertEqual(self.tick(1.,1.002,.02),(0.,0.,False))
        self.tick(1.05,1.002,.02,still=True)
        self.tick(1.1,1.002,.02,still=True)
        self.assertEqual(self.f.index,0)
        self.tick(1.26,1.002,.02,still=True)
        self.assertEqual(self.events[-1][1]['travel_m'],1.002)
        v,w,_ = self.tick(1.31,1.002,.02,still=True)
        self.assertEqual(v,0.)
        self.assertGreater(w,0.)

    def test_map_veto_and_large_drift_stop(self):
        self.tick(0.,0.)
        with self.assertRaisesRegex(RuntimeError,'tracking lost'):
            self.tick(.5,.5,yaw=.42)
        self.field.clear.return_value = False
        with self.assertRaisesRegex(RuntimeError,'blocked'):
            self.tick(.5,.5)

    def test_turn_deadband_and_stationary_release(self):
        self.f.index=1
        self.tick(0.,1.)
        v,w,_=self.tick(1.,1.,yaw=math.radians(88.5),still=True)
        self.assertEqual(v,0.)
        self.assertAlmostEqual(w,.08)
        self.assertEqual(self.events[-1][0],'turn_progress')
        self.assertEqual(self.tick(1.1,1.,yaw=math.radians(89.3)),(0.,0.,False))
        self.assertFalse(self.tick(1.2,1.,yaw=math.radians(89.3),still=True)[2])
        self.assertTrue(self.tick(1.45,1.,yaw=math.radians(89.3),still=True)[2])

    def test_turn_stall_and_absolute_heading(self):
        self.f.index=1
        self.tick(0.,1.,yaw=math.radians(2.))
        self.assertEqual(self.tick(1.,1.,yaw=math.radians(90.)),(0.,0.,False))
        self.tick(2.,1.,yaw=math.radians(86.),still=True)
        with self.assertRaisesRegex(RuntimeError,'turn stalled'):
            self.tick(6.1,1.,yaw=math.radians(86.),still=True)

    def test_turn_sign_and_wrap(self):
        for degrees in (-90.,90.,180.,-180.):
            start=math.radians(173.)
            self.f.begin([Step(1,'turn_deg',degrees,np.array([0.,0.,start]),
                          np.array([0.,0.,start+math.radians(degrees)]))],0.)
            self.assertGreater(self.tick(0.,0.,yaw=start)[1]*degrees,0.)
            for i in range(1,5):
                yaw=(start+math.radians(degrees)*i/4+math.pi)%(2*math.pi)-math.pi
                self.tick(i*.2,0.,yaw=yaw,still=i==4)
            self.assertTrue(self.tick(1.1,0.,yaw=yaw,still=True)[2])

    def test_resume_same_distance_then_turn(self):
        course = Course(ROOT/'race_v2.yaml', base_only=True, straight_test=True)
        io = Mock()
        m = Mission(course,io)
        m.follower = self.f
        course.route.legs[0] = self.f.leg
        def step(t,x,state='CLEAR',still=True):
            pose = np.array([x,0.,0.])
            io.base.return_value = BaseSample(pose,still,t,{},pose)
            m.obstacle_state = state
            m.tick(t)
            return io.drive.call_args.args
        m.start(0.)
        step(0.,0.)
        self.assertGreater(step(.1,0.)[0],0.)
        self.assertEqual(step(3.,.6,'IR',False),(0.,0.,False))
        self.assertEqual(step(4.,.61,'IR'),(0.,0.,False))
        self.assertEqual(step(5.,.61),(0.15,0.,True))
        self.assertEqual(step(8.,1.),(0.,0.,False))
        step(8.25,1.)
        self.assertGreater(step(8.3,1.)[1],0.)
        self.assertEqual([e['event'] for e in m.events if e['event'].startswith('ir_')],
                         ['ir_pause','ir_resume'])
        self.assertEqual([e['travel_m'] for e in m.events if 'travel_m' in e],[1.])
        self.assertEqual(step(8.4,1.,'CONTACT'),(0.,0.,False))
        self.assertEqual(m.phase,'ABORTED')
        self.assertEqual(step(8.5,1.),(0.,0.,False))

    def test_ir_releases_after_clear_samples_and_contact_latches(self):
        def twist():
            return NS(linear=NS(x=0.),angular=NS(z=0.))
        modules = {'rclpy':Mock(),'rclpy.node':NS(Node=object),'rclpy.signals':Mock(),
                   'geometry_msgs.msg':NS(Twist=twist),'std_msgs.msg':NS(Bool=NS,String=NS),
                   'create_msgs.msg':Mock()}
        with patch.dict(sys.modules,modules):
            cls = runpy.run_path(str(ROOT/'src/lab7_competition/lab7_competition/obstacle_avoidance_light.py'))['ObstacleAvoidanceLight']
        import time
        obj = NS(ready_pub=Mock(),pub=Mock(),state_pub=Mock(),last_bumper=time.monotonic(),sensor_timeout=2.,
                 trigger_samples=2,release_samples=3,hit_count=0,clear_count=0,
                 use_flags=True,use_raw=False,use_bumper_backup=True,
                 stop_only=True,hazard=False,phase='CLEAR',get_logger=Mock(),light_hits=[True]*6,
                 left_pressed=False,right_pressed=False)
        cls.avoidance_control(obj)
        obj.pub.publish.assert_not_called()
        fields = cls.bumper_detect.__globals__
        msg = NS(**{k:0 for k in fields['LIGHT_FLAG_FIELDS']+fields['LIGHT_SIGNAL_FIELDS']},
                 is_left_pressed=False,is_right_pressed=False)
        for hit,expected in [(True,'CLEAR'),(True,'IR'),(False,'IR'),(False,'IR'),(False,'CLEAR')]:
            msg.is_light_center_left = hit
            cls.bumper_detect(obj,msg)
            cls.avoidance_control(obj)
            self.assertEqual(obj.state_pub.publish.call_args.args[0].data,expected)
        self.assertEqual(obj.pub.publish.call_count,3)
        msg.is_right_pressed = True
        cls.bumper_detect(obj,msg)
        msg.is_right_pressed = False
        for _ in range(4):
            cls.bumper_detect(obj,msg)
            cls.avoidance_control(obj)
        self.assertEqual(obj.phase,'CONTACT')
        for call in obj.pub.publish.call_args_list:
            cmd = call.args[0]
            self.assertEqual((cmd.linear.x,cmd.angular.z),(0.,0.))
