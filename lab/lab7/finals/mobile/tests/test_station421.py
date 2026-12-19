"""The same switch path as ROS, with positive and negative release cases."""
from itertools import product
from math import cos,sin,pi
from unittest import TestCase
from unittest.mock import patch
from field import setup
from navigation import Navigator
from recovery import TouchInput,BACK,ZERO
from robot import Lease
from survey import configure
from station import prompt

class Dock(TestCase):
    def start(self,i=3,rem=.12):
        f,h,r=setup()
        configure(h,r,None)
        self.n=n=Navigator(f,h,r)
        n.i=i
        n.reset_leg()
        u,v=n.leg['to']
        n.x,n.y,n.yaw=u-rem*n.c,v-rem*n.s,n.angle
        n.travel=n.leg['length']-rem
        n.prev=n.pose
        n.time=n.enter=n.progress_time=20.
        self.od=[*n.pose,0.,0.]
        for j in range(19,0,-1):
            n.trail.append((20-j*.1,n.x-.0032*j*n.c,n.y-.0032*j*n.s,n.angle))
        self.touch=TouchInput()
        self.sent=[]
        self.l=Lease(h,self.sent.append)
        self.step()
    def step(self,side=None,ds=0.,speed=0.,flags=None):
        n,l=self.n,self.l
        t=n.time+.1
        self.od[0]+=ds*n.c
        self.od[1]+=ds*n.s
        self.od[3]=speed
        l.beat=t
        with patch('robot.clock',return_value=t):
            self.touch.update(side,True,l,n,self.od,0.)
            if l.reason:return ZERO
            lights=flags or [False]*6
            cmd=n.tick(t,self.od,[3000 if v else 0 for v in lights],lights,
                       touch=self.touch.take(),ir_stamp=t)
            return l.send(cmd,started=t,odom=t,bumper=t,nav=n)
    def confirm(self):
        key=prompt(self.n)
        self.assertIsNotNone(key)
        self.l.dock_signal(self.n)
        self.l.reply=key
        self.assertEqual(self.l.dock_signal(self.n),key)
    def test_wait_without_contact_and_split_signal(self):
        self.start()
        self.n.x,self.n.y=self.n.leg['to']
        self.n.transition('dwell')
        self.n.enter=1.
        self.l.dock_signal(self.n)
        self.l.reply='C-999'
        self.assertIsNone(self.l.dock_signal(self.n))
        self.assertEqual(self.step(),ZERO)
        self.assertEqual(self.n.state,'dwell')
        self.confirm()
        self.assertEqual(self.step(),ZERO)
        self.assertEqual((self.n.i,self.n.state),(4,'turn'))
    def test_input_matching(self):
        for name in ('A','B','C'):
            l=Lease(setup()[1],lambda cmd:None)
            l.station_key=name+'-43210'
            with patch('robot.os.read',side_effect=[b'live\ndepart Z-1\ndepar',b't '+name.encode()+b'-432',b'10\n',b'']):
                l.read_master()
            self.assertEqual(l.reply,l.station_key)
            self.assertTrue(l.reason)
    def test_last_approach_all_directions(self):
        for i in (3,8,11):
            outputs=[]
            for mask in ([False]*6,[True,True,False,False,False,False],
                         [False]*4+[True,True],[True]*6):
                self.start(i)
                outputs.append(self.step(flags=mask))
                self.assertEqual(self.n.mode,'station_approach')
            self.assertEqual(len(set(outputs)),1)
            self.assertGreater(outputs[0][0],0.)
            self.assertLessEqual(outputs[0][0],.032)
        self.start(3,.39)
        self.step(flags=[True]*6)
        self.assertNotEqual(self.n.mode,'station_approach')
    def test_tap_wait_and_depart(self):
        for i,side in product((3,8,11),('left','right','both')):
            self.start(i)
            self.assertEqual(self.step(side),ZERO)
            self.assertEqual(self.n.state,'dock_brake')
            self.assertEqual(self.sent[-2],ZERO)
            for _ in range(6):self.assertEqual(self.step(),ZERO)
            self.assertEqual(self.n.state,'dock_wait')
            since=self.n.enter
            for _ in range(310):
                self.assertEqual(self.step(),ZERO)
                if self.n.i!=i:break
            self.assertEqual(self.n.state,'dock_wait')
            self.confirm()
            self.assertEqual(self.step(),ZERO)
            self.assertFalse(self.l.reason)
            self.assertGreaterEqual(self.n.time-since,30.)
            self.assertEqual(self.n.state,'dock_clear')
            contact=self.n.station_contact
            self.assertEqual(contact['side'],side)
            self.assertEqual(contact['release_m'],0.)
            phases=[]
            for _ in range(30):
                moving=self.l.output==BACK
                cmd=self.step(None,-.0022 if moving else 0.,-.022 if moving else 0.)
                self.assertIn(cmd,(ZERO,BACK))
                if not phases or phases[-1]!=self.n.state:
                    phases.append(self.n.state)
                if self.n.state=='turn':break
            self.assertEqual(phases,['dock_clear','dock_space','dock_ready','turn'])
            self.assertIn(BACK,self.sent)
            self.assertGreaterEqual(contact['space_m'],.018)
            self.assertLessEqual(contact['backed'],contact['plan']['limit_m'])
            self.assertEqual((self.n.i,self.n.state),(i+1,'turn'))
            cmd=self.step()
            self.assertTrue(cmd[0]==0 and abs(cmd[1])>.2)
            self.assertIsNone(self.n.station_contact)
            self.assertEqual(self.n.mode,'track')
    def test_early_release_cannot_skip_missing_path_or_stalled_reverse(self):
        for i,missing in product((3,8,11),(True,False)):
            self.start(i)
            if missing:self.n.trail.clear()
            self.step('left')
            for _ in range(10):self.step()
            self.confirm()
            for _ in range(25):
                self.assertIn(self.step(),(ZERO,BACK))
                self.assertEqual(self.n.i,i)
                if self.n.state=='fault':break
            if missing:
                self.assertNotIn(BACK,self.sent)
                self.assertEqual(self.n.state,'dock_wait')
            else:
                self.assertIn(BACK,self.sent)
                self.assertEqual(self.n.reason,'station clearance reverse stalled')
    def test_held_until_backed_away(self):
        for i,side in product((3,8,11),('left','right','both')):
            self.start(i)
            for j in range(320):
                if j==10:self.confirm()
                self.assertEqual(self.step(side),ZERO)
                if self.n.state=='dock_back':break
            self.assertEqual(self.n.state,'dock_back')
            self.assertEqual(self.step(side),BACK)
            self.assertEqual(self.step(side,-.0022,-.022),BACK)
            self.assertEqual(self.step(None,-.0022,-.022),ZERO)
            self.assertEqual(self.n.state,'dock_clear')
            for _ in range(5):
                self.assertEqual(self.step(),ZERO)
                if self.n.state=='dock_space':break
            self.assertEqual(self.n.state,'dock_space')
            for _ in range(16):
                moving=self.l.output==BACK
                self.step(None,-.0022 if moving else 0.,-.022 if moving else 0.)
                if self.n.state=='dock_ready':break
            self.assertEqual(self.n.state,'dock_ready')
            self.assertGreaterEqual(self.n.station_contact['space_m'],.018)
            self.assertLessEqual(self.n.station_contact['backed'],.036)
            for _ in range(4):
                if self.n.state=='turn':break
                self.assertEqual(self.step(),ZERO)
            self.assertEqual(self.n.state,'turn')
            self.assertFalse(self.l.reason)
    def test_stuck_and_no_track(self):
        for i,missing in product((3,8,11),(True,False)):
            self.start(i)
            if missing:self.n.trail.clear()
            for j in range(330):
                if j==10:self.confirm()
                moving=self.l.output==BACK and not missing
                cmd=self.step('left',-.0022 if moving else 0.,-.022 if moving else 0.)
                self.assertIn(cmd,(ZERO,BACK))
                if self.n.state=='fault':break
            self.assertEqual(self.n.state,'dock_wait' if missing else 'fault')
            self.assertEqual(self.l.output,ZERO)
            if missing:self.assertNotIn(BACK,self.sent)
    def test_settled_distance_decides_turn_at_every_station(self):
        # A late release leaves under 18 mm to the brake command, yet the
        # measured stop can still fit inside the verified 36 mm track.
        for i,coast in product((3,8,11),(False,True)):
            self.start(i)
            for _ in range(10):self.step('both')
            self.confirm()
            self.step('both')
            self.assertEqual(self.step('both'),BACK)
            for _ in range(4):self.assertEqual(self.step('both',-.0022,-.022),BACK)
            self.assertEqual(self.step(None,-.0022,-.022),ZERO)
            r=self.n.station_contact
            for _ in range(22):
                moving=self.l.output==BACK
                self.step(None,-.0022 if moving else 0.,-.022 if moving else 0.)
                if self.n.state=='dock_ready':break
            self.assertEqual(self.n.state,'dock_ready')
            self.assertLess(r['target']-r['release_m'],.018)
            self.assertLess(r['space_m'],.018)
            if coast:
                for _ in range(2):self.assertEqual(self.step(None,-.0022,-.022),ZERO)
            for _ in range(6):
                self.assertEqual(self.step(),ZERO)
                if self.n.state in ('fault','turn'):break
            self.assertEqual(self.n.state,'turn' if coast else 'fault')
            self.assertEqual(r['space_m']>=.018,coast)
            self.assertLessEqual(r['backed'],r['plan']['limit_m'])
    def test_nonstation_and_fast_contact_latch(self):
        for i,rem,speed in [(2,.10,0.),(3,.45,.03),(3,.12,.14)]:
            self.start(i,rem)
            self.assertEqual(self.step('both',speed=speed),ZERO)
            self.assertTrue(self.l.reason)
    def test_no_switch_no_extra_drive(self):
        self.start()
        self.n.x,self.n.y=self.n.leg['to']
        self.assertEqual(self.step(),ZERO)
        self.assertEqual(self.n.state,'settle')

