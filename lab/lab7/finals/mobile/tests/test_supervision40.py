"""Regression tests anchored at the first divergent V3.9 drive command."""
import unittest
from copy import deepcopy
from lane_check import initial

class Supervision(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=initial()

    def setUp(self):
        self.n,self.cmd,self.q,_=deepcopy(self.seed)
        self.n.ratios=[1.]*6
        self.n.ir_stamp+=.01

    def decide(self,z,cross=0.,flags=(False,)*6):
        return self.n.arbitrate(z,flags,1.5,cross,0.,.04,0.,.04)

    def test_recorded_command(self):
        self.assertAlmostEqual(self.n.time,259.750774072)
        self.assertEqual(self.q['cmd'],[0.,.38])
        self.assertFalse(any(self.q['flags']))
        self.assertEqual(self.n.mode,'parallel_left')
        self.assertAlmostEqual(self.cmd[0],.04)
        self.assertGreater(self.cmd[1],0.)
        self.assertLess(self.cmd[1],.04)

    def test_both_sides_converge_to_parallel(self):
        for channel,sign in [(0,-1),(5,1)]:
            z=[0]*6
            z[channel]=100
            self.n.ir_stamp+=.05
            v,w=self.decide(z)
            self.assertGreater(v,0.)
            self.assertGreater(w*sign,0.)
            self.assertEqual(self.n.decision['action'],'parallel')
            self.assertEqual(self.decide(z,sign*.02),(.04,0.))

    def test_flag_preempts_parallel(self):
        self.decide([0,0,0,0,0,100],flags=(False,)*5+(True,))
        self.assertEqual(self.n.mode,'escape_left')

    def test_transient_and_persistent_blockage(self):
        z=[0,0,220,220,0,0]
        for _ in range(4):
            self.assertNotEqual(self.decide(z),(0.,0.))
            self.assertEqual(self.n.state,'drive')
        self.assertIn(self.n.search_sign,(-1,1))
        self.n.ir_stamp+=.05
        self.assertGreater(self.decide([0]*6)[0],0.)
        self.assertEqual(self.n.search_sign,0)
        for state in ['drive','drive','drive']:
            self.n.ir_stamp+=.05
            self.assertNotEqual(self.decide(z),(0.,0.))
            self.assertEqual(self.n.state,state)

    def test_emergency_and_contact_bypass_retry(self):
        self.assertNotEqual(self.decide([0,0,300,300,0,0]),(0.,0.))
        self.assertEqual(self.n.state,'drive')
        n=deepcopy(self.seed[0])
        self.assertEqual(n.tick(n.time+.05,self.q['odom'],self.q['ir'],contact=True),(0.,0.))
        self.assertEqual(n.state,'fault')

    def test_visual_residual_does_not_replace_velocity(self):
        n=self.n
        self.assertTrue(n.visual_lock)
        n.filter.pose=lambda:n.pose
        od=self.q['odom'][:3]+[.04,0.]
        n.tick(n.time+.05,od,n.h['ir_baseline'])
        self.assertEqual(n.still,n.time)

