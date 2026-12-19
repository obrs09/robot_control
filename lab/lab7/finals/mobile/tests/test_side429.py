import unittest
from copy import deepcopy
from types import SimpleNamespace
from math import dist
from recovery import TouchInput,ZERO,BACK
from robot import Lease
from side429 import seed,build,ss,sample,hit,impact,continue_fixed
from wall_check import wall

class Field429(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.branch=seed()
        # Isolated reconstruction of the OLD terminal wheel pose for the
        # callback test. Feed the OLD commands as applied control history.
        n=build()
        prior=None
        for q in ss:
            sample(n,q,prior)
            prior=q['cmd']
        assert dist(n.pose,ss[-1]['pose'])<1e-7
        cls.terminal=n

    def test_first_changed_output(self):
        n,cmd,i=self.branch
        self.assertEqual(i+1,1074)
        self.assertLess(ss[i]['cmd'][1],0)
        self.assertGreater(cmd[0],0)
        self.assertGreater(cmd[1],0)
        self.assertEqual(n.decision['action'],'wheel_side_departure')

    def test_mirrored_optical_action_has_same_speed_opposite_turn(self):
        src,_,i=self.branch
        out=[]
        for mirrored in (False,True):
            n=deepcopy(src)
            c=n.closing
            c.departure=None;c.departure_held=0.
            sign,side,diag,u,v,b,start,peak=c.arc
            flags=ss[i]['flags'][:]
            z=[max(0.,(x-a)/g)/k for x,a,g,k in zip(ss[i]['ir'],n.h['ir_baseline'],n.h['ir_gain'],n.ratios)]
            rem,cross,e=ss[i]['errors']
            rate=ss[i]['odom'][4]
            if mirrored:
                south=n.y-n.field.ray(n.x,n.y,0.,-1.)
                north=n.y+n.field.ray(n.x,n.y,0.,1.)
                n.y=south+north-n.y
                n.prev=(n.prev[0],-n.prev[1],-n.prev[2])
                c.arc=(-sign,5-side,5-diag,u,-v,-b,start,peak)
                flags.reverse();z.reverse();n.ratios=n.ratios[::-1]
                cross=-cross;e=-e;rate=-rate
            cmd=c.drive(n,z,flags,rem,cross,e,.04,rate)
            self.assertEqual(n.decision['action'],'wheel_side_departure')
            out.append(cmd)
        self.assertGreater(out[0][0],0.)
        self.assertGreater(out[0][1],0.)
        self.assertAlmostEqual(out[0][0],out[1][0])
        self.assertAlmostEqual(out[0][1],-out[1][1])

    def test_branch_clearances(self):
        for k in range(15,20):
            for geometry,light in ((True,False),(False,False),(True,True)):
                with self.subTest(k=k,geometry=geometry,light=light):
                    r=continue_fixed(self.branch,k,geometry,light)
                    self.assertFalse(r['hit'],r)
                    self.assertEqual(r['leg'],3,r)
                    self.assertEqual(r['state'],'drive',r)
                    self.assertGreater(r['min_gap_m'],0)
                    self.assertGreater(r['before_turn_away_m'],0)
                    if light:self.assertGreater(r['strong_ticks'],0)

    def test_right_measured_left_mirrored_callback_and_back(self):
        for side in ('right','left'):
            for skew in (-.0025,0.,.0025):
                with self.subTest(side=side,skew=skew):
                    n=deepcopy(self.terminal)
                    ti,lease,sent=impact(skew,side)
                    proof=ti.take_speed_proof()
                    self.assertEqual(sent,[ZERO])
                    self.assertFalse(lease.reason)
                    self.assertLess(max(proof['segment_mps']),.065)
                    self.assertIsNone(ti.take_speed_proof())
                    cmd=n.tick(n.time+.025,hit['odom'],hit['raw'],hit['flags'],ir_stamp=n.time+.025,
                               touch=ti.take(),touch_speed_proof=proof,previous_cmd=ZERO)
                    self.assertEqual((n.state,cmd),('relief_brake',ZERO))
                    self.assertEqual(n.relief['sign'],1 if side=='right' else -1)
                    o=[*hit['odom'][:3],0.,0.]
                    for j in range(3):
                        cmd=n.tick(n.time+.1,o,hit['raw'],hit['flags'],ir_stamp=n.time+.1,touch=side)
                    self.assertEqual((n.state,cmd),('relief_back',BACK))

    def test_changed_or_unreleased_switch(self):
        for side,other in [('right','left'),('left','right')]:
            for new in (other,'both'):
                ti,lease,_=impact(side=side)
                ti.update(new,True,lease,self.terminal,hit['odom'],0.)
                self.assertEqual(lease.output,ZERO)
                self.assertTrue(lease.reason)
            n=deepcopy(self.terminal);ti,_,_=impact(side=side)
            n.tick(n.time+.025,hit['odom'],hit['raw'],hit['flags'],ir_stamp=n.time+.025,
                   touch=ti.take(),touch_speed_proof=ti.take_speed_proof(),previous_cmd=ZERO)
            o=[*hit['odom'][:3],0.,0.]
            for j in range(25):
                cmd=n.tick(n.time+.1,o,hit['raw'],hit['flags'],ir_stamp=n.time+.1,touch=side)
            self.assertEqual(n.state,'fault')
            self.assertEqual(cmd,ZERO)

    def test_overspeed_and_stale_data(self):
        for case in ('no_frames','same_stamp','travel','twist','reverse','fast_command','stale','both'):
            for side in ('left','right'):
                with self.subTest(case=case,side=side):
                    ti=TouchInput(); sent=[]
                    lease=Lease(self.terminal.h,sent.append)
                    v=.081 if case=='twist' else .0722
                    speed=.07 if case=='travel' else -.05 if case=='reverse' else .055
                    cmd=(.08 if case=='fast_command' else .04,0.)
                    for j in range(5):
                        o=[j*.1*speed,0.,0.,v if j==4 else .057,0.]
                        if case!='no_frames':
                            ti.odometry(10**9+(0 if case=='same_stamp' else j*10**8),('o','b'),o,cmd)
                    lease.output=cmd
                    ti.update('both' if case=='both' else side,True,lease,self.terminal,o,.30 if case=='stale' else .01)
                    self.assertTrue(lease.reason)
                    self.assertEqual(lease.output,ZERO)

    def test_complete_physical_response_on_both_walls(self):
        for side in ('left','right'):
            for angle in (4,9,15):
                for delay in (1,2,4):
                    with self.subTest(side=side,angle=angle,delay=delay):
                        r=wall(side,angle,delay)
                        self.assertTrue(r['success'],r)
                        self.assertFalse(r['rehit'],r)
                        self.assertGreater(r['escape_angle_rad']*(1 if side=='right' else -1),0.)
                        self.assertEqual(r['phases'],['relief_brake','relief_back','relief_release',
                                             'relief_turn','relief_check','relief_forward','drive'])
                        self.assertGreater(r['progress'],.20)

