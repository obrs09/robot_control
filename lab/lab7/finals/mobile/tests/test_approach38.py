"""A diagonal echo is a steering input, not a declaration of a closed exit."""
import unittest
from copy import deepcopy
from collections import deque
from approach_check import initial,drive_leg

class ExitView(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=initial()

    def test_only_diverges_at_last_recorded_fault(self):
        n,cmd,x,_=self.seed
        self.assertAlmostEqual(n.time,154.051037824)
        self.assertEqual((x['state'],n.state,cmd),('fault','settle',(0.,0.)))
        self.assertEqual(x['flags'][:3],[False,True,True])
        self.assertTrue(n.corner_plan['inspect_exit'])
        self.assertGreater(n.corner_plan['turn_rad'],0.)
        self.assertLess(abs(n.errors()[0]-n.corner_plan['coast_m']),.005)

    def inspection(self):
        n=deepcopy(self.seed[0])
        n.next_leg()
        n.yaw=n.angle
        n.pivot_reference=None
        n.transition('inspect_exit')
        n.exit_scan=deque(maxlen=3)
        return n

    def scan(self,n,k,channel=None,stamp=None,contact=False):
        raw=list(n.h['ir_baseline'])
        bits=[False]*6
        if channel is not None:
            raw[channel]+=140
            bits[channel]=True
        t=n.enter+k*.10
        return n.tick(t,[*n.prev,0.,0.],raw,bits,contact=contact,ir_stamp=t if stamp is None else stamp)

    def test_diagonal_only_after_turn(self):
        for channel in (1,4):
            n=self.inspection()
            for k in (1,2,3):
                self.assertEqual(self.scan(n,k,channel),(0.,0.))
            self.assertEqual(n.state,'drive')
            cmd=self.scan(n,1,channel)
            self.assertEqual(n.state,'drive')
            self.assertLess(cmd[1] if channel==1 else -cmd[1],0.)

    def test_pose_check_not_gated_by_ir_frames(self):
        n=self.inspection()
        stamp=n.enter+.05
        for k in (1,2,3):
            self.assertEqual(self.scan(n,k,stamp=stamp),(0.,0.))
        self.assertEqual(n.state,'drive')
        self.assertIsNone(n.exit_scan)
        self.assertEqual(self.scan(n,5,contact=True),(0.,0.))
        self.assertEqual(n.reason,'physical bumper')

    def test_geometry(self):
        for gain in (1.,1.035):
            for delay in (1,4):
                r=drive_leg(self.seed,delay,.04,gain)
                self.assertTrue(r['success'],r)
        r=drive_leg(self.seed,2,.02,1.,blocked=True)
        self.assertTrue(r['inspected'])
        self.assertGreater(r['min_gap_m'],0.)
        self.assertFalse(r['success'])
        self.assertEqual(r['reason'],'outside tracking envelope')

