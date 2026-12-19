import unittest
from copy import deepcopy
from field416 import samples,inspect,make
from recovery import rollback_plan,BACK
from closing import ClosingWall
from snapshots import step

class Field416(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows=samples()
        cls.n,cls.report=inspect(cls.rows)

    def test_incident(self):
        d=self.report
        self.assertEqual(d['samples'],1374)
        self.assertEqual(d['first_change']['sample'],28)
        self.assertTrue(.035<d['forced_history_brake']['launch_m']<=.055)
        self.assertLess(d['forced_history_brake']['forward_odom'],1.15)
        self.assertEqual(d['filter_tag4_shift_m'],0.)
        self.assertLess(d['original_tag4_shift_m'],-.07)
        a=d['forced_history_arc']
        self.assertLess(a['t'],self.rows[-1]['control_s']-10.)
        self.assertGreater(a['cmd'][0],0.)
        self.assertGreater(a['cmd'][1],a['recorded'][1])
        self.assertEqual(self.n.state,'relief_brake')

    def test_short_track_verified_twice(self):
        for changed in (False,True):
            n=deepcopy(self.n)
            p=rollback_plan(n)
            self.assertLess(p['limit_m'],.015)
            self.assertLessEqual(p['limit_m']+.009,p['track_m']+1.e-10)
            self.assertLess(p['stop_m'],p['limit_m'])
            if changed:n.trail.clear()
            r=self.rows[-1]
            for j in range(3):
                t=n.time+.1
                cmd=n.tick(t,r['odom'][:3]+[0.,0.],r['ir'],r['flags'],ir_stamp=t)
            self.assertEqual(n.state,'fault' if changed else 'relief_back')
            self.assertEqual(cmd,(0.,0.) if changed else BACK)

    def test_symmetric_steering_no_pose_changes(self):
        n=make()
        for q in self.rows[:1122]:step(n,q)
        for sign in (-1,1):
            c=ClosingWall()
            pose=n.pose
            n.prev=(0.,0.,0.)
            for k in range(60):
                n.ir_stamp+=.1
                n.travel+=.006
                z=[0.]*6
                side=5 if sign>0 else 0
                z[side]=(20+3*k)/n.ratios[side]
                cmd=c.drive(n,z,[False]*6,1.2,sign*.045,0.,.04,0.)
            self.assertGreater(cmd[0],0.)
            self.assertGreater(sign*cmd[1],0.)
            self.assertEqual(pose,n.pose)
            z[2]=300.
            self.assertIsNone(c.drive(n,z,[False]*6,1.2,sign*.045,0.,.04,0.))
            self.assertIsNone(c.arc)

