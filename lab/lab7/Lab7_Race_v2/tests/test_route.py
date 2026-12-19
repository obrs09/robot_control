from pathlib import Path
import json
import math
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
for directory in ('src/lab7_competition', 'src/lab6_pick_place'):
    sys.path.insert(0,str(ROOT/directory))
from lab7_competition.course import Course, default_course
from lab7_competition.localization import MapOdom
from lab7_competition.mission import BaseSample, Mission
from lab7_competition.navigation import FieldClearance
from lab7_competition.route import Route, RouteFollower, Step


class RouteTests(unittest.TestCase):
    def setUp(self):
        self.course = Course(ROOT/'runs/command_route/course.yaml')
        self.cfg = self.course.mobile
        self.pose = self.course.start.copy()
        self.field = FieldClearance(self.course)

    def test_route_overlay_inherits_hardware_and_produces_portable_snapshot(self):
        base = Course(ROOT/'src/lab7_competition/config/course.yaml')
        self.assertIsNone(base.route)
        with patch.object(Path,'cwd',return_value=ROOT):
            self.assertEqual(default_course('fallback.yaml'),ROOT/'my_route.yaml')
        self.assertEqual(self.course.order,['a','b','c'])
        for name,station in base.stations.items():
            np.testing.assert_allclose(self.course.route.docks[name],station['dock_pose'],atol=1e-10)
            self.assertEqual(self.course.stations[name]['chute_tcp_m'],station['chute_tcp_m'])
        cfg = yaml.safe_load(self.course.snapshot)
        del cfg['visit_order'], cfg['map']['finish']
        del cfg['stations']['a']['dock']
        with tempfile.TemporaryDirectory() as tmp:
            base_path=Path(tmp)/'hardware.yaml'
            hardware=yaml.safe_load(base.snapshot)
            hardware['stations']['a']['robot_ip']='192.168.2.38'
            base_path.write_text(yaml.safe_dump(hardware),encoding='utf-8')
            profile=Path(tmp)/'route.yaml'
            overlay={'base_course':base_path.name,'mobile':self.cfg,'route':cfg['route']}
            profile.write_text(yaml.safe_dump(overlay),encoding='utf-8')
            merged=Course(profile)
            self.assertEqual(merged.hardware_dir,base_path.parent)
            self.assertEqual(merged.stations['a']['robot_ip'],'192.168.2.38')
            self.assertNotIn('base_course',yaml.safe_load(merged.snapshot))
            path=Path(tmp)/'single.yaml'
            path.write_text(yaml.safe_dump(cfg),encoding='utf-8')
            copy=Course(path)
            self.assertEqual(copy.order,self.course.order)
            np.testing.assert_allclose(copy.stations['a']['dock_pose'],self.course.route.docks['a'])

    def test_rejects_invalid_command_wall_and_missing_station(self):
        cfg = yaml.safe_load(self.course.snapshot)
        for bad in ({'forward_m':None},{'turn_deg':True},{'forward_m':-1},
                    {'turn_deg':90,'forward_m':.4},{'wait_tag':'unknown'},{'dock':'wrong'}):
            with self.subTest(step=bad), self.assertRaises(ValueError):
                Route([bad,*cfg['route']],self.pose,cfg['stations'],self.cfg)
        with self.assertRaises(ValueError):
            Route([{'dock':'a'},{'dock':'a'},{'finish':True}],self.pose,cfg['stations'],self.cfg)
        cfg['route'][:0]=[{'turn_deg':-90},{'forward_m':4}]
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'invalid.yaml'
            path.write_text(yaml.safe_dump(cfg),encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'route step 2.*wall'):
                Course(path)

    def test_signed_in_place_turns_across_wrap(self):
        for angle in (-270,-180,180,270):
            with self.subTest(angle=angle):
                pose=self.pose.copy()
                end=pose.copy()
                end[2]+=math.radians(angle)
                step=Step(1,'turn_deg',angle,pose.copy(),end)
                follow=RouteFollower(self.field,self.cfg)
                follow.begin([step],0.)
                total=0.
                for n in range(1000):
                    v,w,arrived=follow.command(BaseSample(pose,True,.05*n),.05*n,lambda *a,**k:None)
                    self.assertEqual(v,0.)
                    self.assertGreaterEqual(w*angle,0.)
                    total+=.05*w
                    pose[2]=math.atan2(math.sin(pose[2]+.05*w),math.cos(pose[2]+.05*w))
                    if arrived: break
                self.assertTrue(arrived)
                self.assertAlmostEqual(math.degrees(total),angle,delta=1.01)

    def test_checkpoint_requires_stationary_fresh_accepted_requested_tag(self):
        s=Step(1,'wait_tag','1',self.pose,self.pose)
        dock=Step(2,'dock','a',self.pose,self.pose)
        route=RouteFollower(self.field,self.cfg)
        route.begin([s,dock],0.)
        events=[]
        def update(stamp,stationary,stamps):
            return route.command(BaseSample(self.pose,stationary,stamp,stamps),stamp,
                                 lambda t,e,**kw:events.append((e,kw)))
        update(1.,False,{'1':1.})
        update(1.2,True,{'1':1.})
        update(1.3,True,{'1':1.2, '2':1.3})
        self.assertEqual(route.index,0)
        update(1.4,True,{'1':1.35})
        self.assertEqual(route.index,1)
        self.assertEqual(next(k['tag'] for e,k in events if e=='route_tag_confirmed'),'1')
        self.assertTrue(update(1.5,True,{})[2])
        route.begin([s,dock],0.)
        update(0.,True,{})
        with self.assertRaisesRegex(RuntimeError,'AprilTag 1'):
            update(9.,True,{'2':8.9})

    def test_wrong_or_rejected_measurements_do_not_satisfy_checkpoint(self):
        c=self.course
        c.start=np.zeros(3)
        c.mobile['base_from_camera']=[0,0,0,0,0,0,1]
        c.mobile['tag_world_poses']={s:[1,0,0,0,0,0,1] for s in ('1','2')}
        loc=MapOdom(c)
        loc.update(100_000_000,0,0,0)
        wrong=np.eye(4)
        good=wrong.copy()
        good[0,3]=1
        loc.observe(200_000_000,'1',wrong)
        loc.observe(200_000_000,'2',good)
        loc.update(250_000_000,0,0,0)
        self.assertNotIn('1',loc.accepted_stamps)
        loc.observe(300_000_000,'1',good)
        loc.observe(300_000_000,'2',good)
        loc.update(350_000_000,0,0,0)
        self.assertEqual(loc.accepted_stamps,dict.fromkeys(('1','2'),300_000_000))

    def test_recorded_route_loads_only_while_physically_parked_and_crosses_with_cargo(self):
        folder=ROOT/'runs/command_route'
        result=json.loads((folder/'result.json').read_text())
        events=json.loads((folder/'events.json').read_text())
        self.assertEqual(result['status'],'FINISHED')
        self.assertEqual(result['wall_contacts'],[])
        self.assertGreater(result['mobile_apriltag']['accepted_while_moving'],0)
        self.assertEqual([e['tag'] for e in events if e['event']=='route_tag_confirmed'],['1','2','3'])
        numbers=[e['number'] for e in events if e['event']=='route_step_done']
        self.assertEqual(numbers,list(range(1,29)))
        with np.load(folder/'trace.npz') as trace:
            t=trace['time']
            poses=trace['qpos'][:,:3]
            for name in self.course.order:
                parked=next(e['t'] for e in events if e['event']=='docked' and e['station']==name)
                last=next(e['t'] for e in events if e['event']=='received' and
                          e['station']==name and e['count']==4)
                targets=[e for e in events if e['event']=='target' and e['station']==name]
                self.assertEqual([e['layer'] for e in targets],[4,3,2,1])
                self.assertTrue(all(parked<=e['t']<=last for e in targets))
                positions=poses[(t>=parked)&(t<=last)]
                self.assertGreater(len(positions),0)
                self.assertLess(np.ptp(positions,axis=0).max(),.003)
                self.assertLess(np.linalg.norm(positions[0,:2]-self.course.stations[name]['dock_pose'][:2]),.023)
                self.assertFalse(any(parked<e['t']<last and e['event']=='route_step_start' for e in events))
            c=next(e['t'] for e in events if e['event']=='received' and e['station']=='c' and e['count']==4)
            hits=[i for i in range(1,len(t)) if t[i-1]>=c and self.course.crossed(poses[i-1,:2],poses[i,:2])]
            self.assertTrue(hits)
            self.assertEqual(int(trace['cargo'][hits[0]]),12)
        missing=json.loads((ROOT/'runs/route_no_tags/result.json').read_text())
        self.assertEqual(missing['status'],'ABORTED')
        self.assertIn('AprilTag 1',missing['reason'])
        self.assertEqual(sum(missing['dispatched'].values()),0)

    def test_no_drive_lease_while_waiting_for_a_tag(self):
        class IO:
            def base(inner):
                return BaseSample(self.pose,True,1.)
            def drive(inner,*values):
                inner.latest=values
        io=IO()
        m=Mission(self.course,io)
        m.staging={}
        m.station='a'
        m.phase='DRIVE'
        m.last_xy=self.pose[:2]
        m.follower.begin([Step(1,'wait_tag','1',self.pose,self.pose)],0.)
        m.tick(1.)
        self.assertEqual(io.latest,(0.,0.,False))


if __name__=='__main__':
    unittest.main()
