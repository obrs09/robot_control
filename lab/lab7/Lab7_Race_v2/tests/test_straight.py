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
    def test_resume_tag_waits_for_new_correct_frame_and_keeps_route_numbers(self):
        for tag,n in [('4',5),('6',9)]:
            for profile in ['my_route.yaml','race_v2.yaml']:
                course=Course(ROOT/profile,base_only=True,straight_test=True,from_tag=tag)
                f=RouteFollower(self.field,course.mobile)
                f.begin(course.route.legs[0],0.)
                self.assertEqual(f.leg[0].number,n)
                np.testing.assert_allclose(course.start,f.leg[0].start)
                def tick(t,seen,stamp):
                    ref=dict(tag=seen,stamp=stamp,tracking=False)
                    sample=BaseSample(course.start,True,t,{},np.zeros(3),ref)
                    return f.command(sample,t,lambda *a,**k:None)
                tick(.1,tag,.05)
                tick(.4,'3',.3)
                self.assertEqual(f.index,0)
                tick(.6,tag,.5)
                self.assertEqual(f.leg[f.index].number,n+1)
                self.assertGreater(tick(.7,tag,.5)[0],0)
                f.begin(course.route.legs[0],1.)
                tick(1.1,'3',1.)
                with self.assertRaisesRegex(RuntimeError,'timed out'):
                    tick(20.,'3',19.99)
        with self.assertRaises(ValueError):
            Course(ROOT/'my_route.yaml',from_tag='4')

    def test_step_six_ir_uses_real_steering_despite_existing_map_offset(self):
        c=Course(ROOT/'my_route.yaml',base_only=True,straight_test=True)
        f=Mission(c,Mock()).follower
        f.begin(c.route.legs[0],11834.)
        f.index=5
        pose=np.array([-1.7236,1.2195,-3.1176])
        original=pose.copy()
        for t in (11834.18,11834.277):
            f.observe_lights(t,[],[4,2,1,0,10,58])
        s=BaseSample(pose,True,11834.3,{},np.array([1.1095,1.7236,1.5948]))
        v,w,_=f.command(s,11834.356,lambda *a,**kw:None)
        self.assertTrue(0<v<=.065 and .15<=w<=.45)
        np.testing.assert_array_equal(pose,original)
        self.assertEqual(f.wall_reading(11834.8),(0,0.))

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
        self.assertEqual(m.events[-1]['remaining_m'],.4)
        self.assertEqual(m.events[-1]['wheel_m'],.6)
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

    def test_step_six_right_wall_keeps_original_endpoint(self):
        c=Course(ROOT/'race_v2.yaml',base_only=True,straight_test=True)
        io=Mock()
        m=Mission(c,io)
        m.start(9722.45)
        def tick(t,x,y,ir,still=False):
            pose=np.array([x,y,math.pi])
            io.base.return_value=BaseSample(pose,still,t,{},pose.copy())
            m.obstacle_state=ir
            m.tick(t)
            self.assertNotEqual(m.phase,'ABORTED',m.reason)
            return io.drive.call_args.args
        tick(9722.50,-1.722858,1.2399,'CLEAR',True)
        m.follower.index=5
        tick(9722.552,-1.722858,1.2399,'CLEAR')
        v,w,enabled=tick(9723.6,-1.822658,1.2399,'SIDE_RIGHT')
        self.assertTrue(enabled)
        self.assertGreater(v,0.)
        self.assertLessEqual(v,.065)
        self.assertGreater(w,0.)
        self.assertGreater(tick(9724.,-1.845358,1.2399,'SIDE_RIGHT')[0],0.)
        self.assertGreater(tick(9727.,-2.03,1.235,'SIDE_RIGHT')[0],0.)
        # Keep the displaced path until the rear clears, then rejoin.
        self.assertGreater(tick(9727.1,-2.036,1.235,'CLEAR')[1],0.)
        self.assertLess(tick(9730.2,-2.225,1.235,'CLEAR')[1],0.)
        self.assertEqual(m.follower.index,5)
        self.assertEqual(tick(9734.,-2.77,1.25,'CLEAR',True),(0.,0.,False))
        tick(9734.25,-2.77,1.25,'CLEAR',True)
        self.assertEqual(m.follower.index,6)
        self.assertGreater(tick(9734.32,-2.77,1.25,'CLEAR',True)[1],0.)
        self.assertEqual([e['event'] for e in m.events if e['event'].startswith('ir_')],['ir_steer','ir_pass','ir_rejoin'])

    def test_left_wall_and_angled_obstacle(self):
        self.f.ir_state='SIDE_LEFT'
        # Compensate for the helper's 2 cm map offset.
        v,w,_=self.tick(0.,0.,-.02)
        self.assertGreater(v,0.)
        self.assertLess(w,0.)
        self.f.ir_state='EDGE_RIGHT'
        v,w,_=self.tick(.1,.01,-.02)
        self.assertEqual(v,0.)
        self.assertGreater(w,0.)
        self.assertEqual(self.tick(.8,.01,-.02,.14),(0.,0.,False))
        self.f.ir_state='CLEAR'
        self.assertGreater(self.tick(.9,.01,-.02,.14)[0],0.)

    def test_optional_reference_keeps_required_absolute_check(self):
        for required in (True,False):
            self.events.clear()
            self.f.begin([Step(5,'wait_tag','4',np.zeros(3),np.zeros(3),required,4.)],0.)
            self.tick(0.,0.,still=True)
            def tick(t,tag,stamp):
                s=BaseSample(np.zeros(3),True,t,{},np.zeros(3),dict(tag=tag,stamp=stamp,tracking=False))
                return self.f.command(s,t,lambda now,event,**kw:self.events.append((event,kw)))[2]
            self.assertFalse(tick(.2,'3',.1))
            self.assertFalse(tick(.9,'4',.1))
            self.assertEqual(tick(1.,'4',.9),not required)
            self.assertEqual(any(name=='route_tag_relative' for name,_ in self.events),not required)

    def test_live_bearing_steers_only_when_fresh(self):
        tag=dict(tag='4',stamp=4.,tracking=True,bearing_rad=-.04,along_m=.002)
        def command(t):
            s=BaseSample(np.zeros(3),False,t,{},np.zeros(3),tag)
            return self.f.command(s,t,lambda *a,**kw:None)
        self.assertLess(command(4.1)[1],0.)
        self.assertAlmostEqual(command(4.6)[1],0.)
        self.f.ir_state='SIDE_RIGHT'
        tag['stamp']=4.65
        self.assertGreater(command(4.7)[1],0.)
        self.f.ir_state='CLEAR'
        self.assertGreater(command(4.8)[1],0.)

    def test_front_ir_pivots_then_passes_and_rejoins_both_sides(self):
        c=Course(ROOT/'my_route.yaml',base_only=True,straight_test=True)
        for sector,sign in [('left',-1),('right',1)]:
            io=Mock()
            m=Mission(c,io)
            m.follower=RouteFollower(self.field,self.f.cfg)
            c.route.legs[0]=self.f.leg
            m.start(0.)
            def tick(t,x,y,yaw,state,flags):
                pose=np.array([x,y,yaw])
                io.base.return_value=BaseSample(pose,False,t,{},pose)
                m.obstacle_state=state
                m.follower.observe_lights(t,flags,[3,2,2,3,1,4])
                m.tick(t)
                self.assertEqual(m.phase,'DRIVE',m.reason)
                return io.drive.call_args.args
            tick(.01,0.,0.,0.,'CLEAR',[])
            tick(.06,0.,0.,0.,'CLEAR',[])
            v,w,armed=tick(.3,.22,0.,0.,'IR',['center_'+sector])
            self.assertTrue(armed and v==0. and 0.<sign*w<=.25)
            self.assertEqual(tick(1.1,.22,0.,sign*.22,'IR',['center_'+sector]),(0.,0.,False))
            self.assertGreater(tick(1.2,.22,0.,sign*.18,'EDGE_'+sector.upper(),['front_'+sector])[0],0.)
            self.assertGreater(tick(1.3,.23,sign*.003,sign*.12,'CLEAR',[])[0],0.)
            self.assertGreater(sign*tick(1.5,.26,sign*.01,0.,'CLEAR',[])[1],0.)
            self.assertLess(sign*tick(4.5,.48,sign*.02,0.,'CLEAR',[])[1],0.)
            self.assertEqual(tick(4.6,.48,0.,0.,'IR',['left','right']),(0.,0.,False))
            self.assertEqual(m.follower.index,0)

    def test_a_corner_is_proactive_and_opposite_wall_wins(self):
        c=Course(ROOT/'my_route.yaml',base_only=True,straight_test=True)
        io=Mock()
        m=Mission(c,io)
        m.start(0.)
        def tick(t,raw):
            pose=np.array([-2.770176,.398476,-1.575845])
            io.base.return_value=BaseSample(pose,True,t,{},pose)
            m.follower.observe_lights(t,[],raw)
            m.tick(t)
            self.assertEqual(m.phase,'DRIVE',m.reason)
            return io.drive.call_args.args
        tick(.01,[0]*6)
        m.follower.index=9
        v,w,_=tick(.1,[0]*6)
        self.assertTrue(0.<v<=.085 and w<0.)
        tick(.15,[2,1,3,2,10,70])
        v,w,_=tick(.20,[3,4,1,3,20,90])
        self.assertTrue(0.<v<=.035 and w>0.)
        self.assertEqual(m.follower.index,9)
        self.assertEqual(m.follower.leg[9].value,.96)

    def test_real_step_six_ir_pause_blocks_turn_until_clear(self):
        course=Course(ROOT/'race_v2.yaml',base_only=True,straight_test=True)
        io=Mock()
        m=Mission(course,io)
        leg=course.route.legs[0]
        m.start(7935.493)
        def sample(t,x,ir):
            pose=np.array([x,1.25,math.pi])
            io.base.return_value=BaseSample(pose,True,t,{},pose.copy())
            m.obstacle_state=ir
            m.tick(t)
            return io.drive.call_args.args
        sample(7935.53,-1.72,'CLEAR')
        m.follower.index=5
        self.assertGreater(sample(7973.63,-1.72,'CLEAR')[0],0.)
        for t in (7982.279,7984.30,7986.40):
            self.assertEqual(sample(t,-2.7,'IR'),(0.,0.,False))
            self.assertEqual(m.follower.index,5)
            self.assertEqual(m.events[-1]['remaining_m'],.07)
            self.assertEqual(m.events[-1]['wheel_m'],.98)
        self.assertEqual(m.events[-1]['event'],'ir_blocked')
        self.assertGreater(sample(7986.5,-2.7,'CLEAR')[0],0.)
        sample(7988.,-2.77,'CLEAR')
        sample(7988.3,-2.77,'CLEAR')
        self.assertGreater(sample(7988.4,-2.77,'CLEAR')[1],0.)

    def test_step_three_logged_overshoot_and_slow_rejoin(self):
        course = Course(ROOT/'my_route.yaml', base_only=True, straight_test=True)
        io = Mock()
        m = Mission(course,io)
        m.start(10501.25)
        # The field route has the first corner at y=1.24 instead of 1.25.
        corner = np.array([0.,1.24,math.pi/2])
        west = np.array([0.,1.24,math.pi])
        course.route.legs[0] = [Step(3,'turn_deg',90.,corner,west),
                                Step(4,'forward_m',1.72,west,np.array([-1.72,1.24,math.pi]))]
        def tick(t,yaw,turned,still,x=-.0002):
            wheel = np.array([1.1318,.0002,.0019+math.radians(turned)])
            io.base.return_value = BaseSample(np.array([x,1.2418,yaw]),still,t,{},wheel)
            m.tick(t)
            return io.drive.call_args.args
        tick(10501.26,1.572688,0.,True)
        tick(10501.30,1.572688,0.,True)
        tick(10502.35,2.1364,32.30,False)
        tick(10503.398,2.8856,75.22,False)
        for n in range(82):
            cmd = tick(10504.399+.05*n,-3.1044,92.02,True)
            if m.follower.index == 1:
                break
        self.assertEqual(m.phase,'DRIVE',m.reason)
        self.assertEqual(m.follower.index,1)
        self.assertEqual(cmd,(0.,0.,False))
        done = m.events[-1]
        self.assertEqual(done['completion'],'stationary_small_residual')
        self.assertEqual((done['number'],done['turned_deg'],done['error_deg']),(3,92.02,-2.13))
        self.assertGreaterEqual(done['t']-10504.399,.65-1.e-6)
        self.assertLess(done['t']-10504.399,1.)
        v,w,enabled = tick(done['t']+.05,-3.1044,92.02,True)
        self.assertTrue(enabled)
        self.assertTrue(0.<v<=.045)
        self.assertLess(w,0.)
        self.assertEqual(m.events[-1]['number'],4)
        self.assertGreater(tick(done['t']+.55,math.pi,89.89,False,-.025)[0],.045)

    def test_turn_handoff_rejects_bad_wheel_map_motion_or_clearance(self):
        a,b = np.zeros(3),np.array([0.,0.,math.pi/2])
        for angle,wheel,still,clear in [(96,96,True,True),(92,80,True,True),
                                        (96,92,True,True),(92.5,92.5,False,True),
                                        (92.5,92.5,True,False)]:
            with self.subTest(angle=angle,wheel=wheel,still=still,clear=clear):
                self.f.begin([Step(3,'turn_deg',90.,a,b),
                              Step(4,'forward_m',1.,b,b+[0.,1.,0.])],0.)
                self.field.clear.return_value=clear
                self.tick(0.,0.)
                def sample(t):
                    s=BaseSample(np.array([0.,0.,math.radians(angle)]),still,t,{},
                                 np.array([0.,0.,math.radians(wheel)]))
                    return self.f.command(s,t,lambda *a,**kw:None)
                for t in (1.,1.6,2.):
                    self.assertEqual(sample(t)[0],0.)
                    self.assertEqual(self.f.index,0)
                with self.assertRaisesRegex(RuntimeError,'turn stalled'):
                    sample(5.1)

    def test_step_seven_logged_small_residual(self):
        start=np.array([0.,0.,math.pi])
        end=np.array([0.,0.,-math.pi/2])
        self.f.begin([Step(7,'turn_deg',90.,start,end),
                      Step(8,'forward_m',1.,end,end+np.array([0.,-1.,0.]))],8444.208)
        initial=-3.1251975178679055
        for t,deg in [(8444.208,0.),(8445.209,28.29),(8446.258,75.87),
                      (8447.258,90.83),(8447.80,90.83),(8448.05,90.83)]:
            yaw=initial+math.radians(deg)
            self.tick(t,0.,yaw=yaw,still=deg==90.83)
        self.assertEqual(self.f.index,1)
        self.assertEqual(self.events[-1][0],'route_step_done')
        self.assertEqual(self.events[-1][1]['completion'],'stationary_small_residual')
        self.assertAlmostEqual(self.events[-1][1]['error_deg'],-1.77,places=2)
        self.assertGreater(self.tick(8448.1,0.,yaw=yaw,still=True)[0],0.)

    def test_yaml_tag_timeout_is_respected(self):
        for required in (True,False):
            self.f.begin([Step(5,'wait_tag','4',np.zeros(3),np.zeros(3),required,4.)],0.)
            self.tick(7969.58,0.,still=True)
            self.assertFalse(self.tick(7969.99,0.,still=True)[2])
            self.assertFalse(self.tick(7970.09,0.,still=True)[2])
            if required:
                with self.assertRaisesRegex(RuntimeError,'timed out'):
                    self.tick(7973.60,0.,still=True)
            else:
                self.assertTrue(self.tick(7973.60,0.,still=True)[2])
                self.assertEqual(self.events[-2][1]['waited_s'],4.02)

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
        for name,expected in [('right','SIDE_RIGHT'),('left','SIDE_LEFT'),
                              ('front_right','EDGE_RIGHT'),('front_left','EDGE_LEFT')]:
            for key in fields['LIGHT_FLAG_FIELDS']:
                setattr(msg,key,key=='is_light_'+name)
            for _ in range(3):
                cls.bumper_detect(obj,msg)
                cls.avoidance_control(obj)
            self.assertEqual(obj.phase,expected)
        self.assertEqual(obj.pub.publish.call_count,3)
        msg.is_light_right=True
        cls.bumper_detect(obj,msg)
        cls.avoidance_control(obj)
        self.assertEqual(obj.phase,'IR')
        self.assertEqual(obj.pub.publish.call_count,4)
        msg.is_light_right=False
        msg.is_light_center_left=True
        cls.bumper_detect(obj,msg)
        cmd=twist()
        cmd.angular.z=-.2
        cls.on_pivot(obj,cmd)
        cls.avoidance_control(obj)
        self.assertEqual(obj.pub.publish.call_args.args[0].angular.z,-.2)
        self.assertEqual(obj.pub.publish.call_args.args[0].linear.x,0.)
        cmd.angular.z=.2
        cls.on_pivot(obj,cmd)
        cls.avoidance_control(obj)
        self.assertEqual(obj.pub.publish.call_args.args[0].angular.z,0.)
        obj.pivot_request=(time.monotonic()-.3,-.2)
        cls.avoidance_control(obj)
        self.assertEqual(obj.pub.publish.call_args.args[0].angular.z,0.)
        obj.pub.publish.reset_mock()
        cmd.angular.z=-.2
        cls.on_pivot(obj,cmd)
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
