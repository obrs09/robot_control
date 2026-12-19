"""The digital bit can disappear when a rotating sensor points away."""
import unittest
from copy import deepcopy
from blue_check import initial

class Blue(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=initial()

    def setUp(self):
        self.n, self.cmd, self.x, _=deepcopy(self.seed)

    def plan(self,signals,flags=(False,)*6,e=0.,rate=0.):
        n=self.n
        n.ir_stamp+=.10
        n.time+=.10
        return n.arbitrate(signals,flags,1.249,n.errors()[1],e,.04,rate,.04)

    def test_first_real_pivot(self):
        self.assertEqual(self.x['cmd'],[0.,.38])
        self.assertEqual(self.cmd,(.04,.38))
        self.assertEqual(self.n.decision['action'],'side_shift')
        self.assertAlmostEqual(self.n.time,283.45067202)
        self.assertFalse(any(self.x['flags']))

    def test_flag_chatter_cannot_reset_distance_or_turn_back(self):
        fixed=self.n.side_shift
        for i in range(12):
            z=[0]*6
            z[5]=(310 if i%2 else 160)/self.n.ratios[5]
            v,w=self.plan(z,(False,)*5+(bool(i%2),))
            self.assertEqual(self.n.side_shift,fixed)
            self.assertGreater(v,0.)
            self.assertGreater(w,0.)
        for _ in range(4):
            self.assertGreater(self.plan([0]*6)[1],0.)
        self.n.lateral_odom+=fixed[1]
        self.plan([0]*6)
        self.assertIsNone(self.n.side_shift)

    def test_mirrored_obstacle_and_completion(self):
        n=self.n
        z=[310/n.ratios[0]]+[0]*5
        v,w=self.plan(z,(True,)+(False,)*5)
        self.assertGreater(v,0.)
        self.assertLess(w,0.)
        self.assertEqual(n.decision['side'],-1)
        n.lateral_odom-=n.side_shift[1]+.001
        self.assertEqual(self.plan(z),(.04,0.))

    def test_front_and_contact_take_priority(self):
        self.assertNotEqual(self.plan([0,0,300,300,0,130]),(0.,0.))
        self.assertEqual(self.n.state,'drive')
        n=deepcopy(self.seed[0])
        self.assertEqual(n.tick(n.time+.05,self.x['odom'],self.x['ir'],contact=True),(0.,0.))
        self.assertEqual(n.state,'fault')

    def test_extreme_edge_protection(self):
        self.assertGreater(self.plan([0,0,0,0,0,2400])[0],0.)
        self.assertEqual(self.n.state,'drive')

