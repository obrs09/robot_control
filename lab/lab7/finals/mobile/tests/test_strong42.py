import unittest
from copy import deepcopy
from strong_check import trace

class StrongReturn(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed,cls.diag=trace()

    def setUp(self):
        self.n=deepcopy(self.seed[0])

    def decide(self,raw,diag,opposite=0.,yaw=.08):
        n=self.n
        n.time+=.1
        n.ir_stamp+=.1
        z=[opposite/n.ratios[0],0,0,0,diag/n.ratios[4],raw/n.ratios[5]]
        return n.arbitrate(z,[False]*5+[raw>=300],.86,.031,yaw,.04,0.,.04)

    def test_actual_tail_and_stall_are_distinct(self):
        d=self.diag
        self.assertEqual(d['old_zero'],64)
        self.assertEqual(d['new_zero'],0)
        self.assertEqual(d['old_feedback_terminal'],'drive stalled')
        self.assertEqual(d['drive_frames'],d['side_control'])
        self.assertEqual(d['first_old_pivot']['sample'],5566)
        self.assertGreater(d['first_old_pivot']['new'][0],0.)

    def test_signal_chatter_and_opposite_reflection(self):
        n=self.n
        n.lateral_odom=n.side_shift[0]+.023
        for adc in [350,480,496,525,601,450,250,610,230,550]:
            v,w=self.decide(adc,55)
            self.assertEqual(n.decision['action'],'side_shift')
            self.assertGreater(v,0.)
        self.decide(520,55,opposite=155)
        self.assertEqual(n.decision['extension_m'],0.)
        self.assertEqual(n.decision['bearing_rad'],0.)

    def test_return_requires_space(self):
        n=self.n
        self.assertGreater(self.decide(300,15,yaw=.28)[0],0.)
        self.assertTrue(n.decision['return_arc'])
        n.field.clear=lambda x,y:n.h['radius']+.005
        self.assertGreater(self.decide(300,15,yaw=.28)[0],0.)
        self.assertFalse(n.decision.get('return_arc'))

    def test_contact_and_extreme_side(self):
        n=self.n
        self.assertGreater(self.decide(1000,10)[0],0.)
        self.assertEqual(n.state,'drive')
        n=deepcopy(self.seed[0])
        self.assertEqual(n.tick(n.time+.05,self.seed[2]['odom'],[0]*6,contact=True),(0.,0.))
        self.assertEqual(n.reason,'physical bumper')


    def test_entire_single_outer_input_range(self):
        # Fixed, aligned through-lane pose. Each sample starts with the
        # manoeuvre active. Test both digital states, including disagreement.
        from copy import copy
        for channel,sign in ((5,1),(0,-1)):
            for active in (False,True):
                flags=[False]*6
                flags[channel]=active
                for raw in range(4096):
                    n=copy(self.n)
                    n.events=[]
                    n.parallel_side=n.escape=sign
                    n.ir_stamp+=.1
                    n.release_frames=0
                    z=[0.]*6
                    power=max(0,raw-n.h['ir_baseline'][channel])/n.h['ir_gain'][channel]
                    z[channel]=power/n.ratios[channel]
                    v,w=n.arbitrate(z,flags,.86,0.,0.,.04,0.,.04)
                    self.assertGreater(v,0.,(raw,channel,active))
                    self.assertGreaterEqual(w*sign,0.)
                    self.assertEqual(n.decision['action'],'side_shift')

    def test_raw_gate_and_front_preemption(self):
        for channel in (0,5):
            for raw in (2351,3000,4095):
                n=deepcopy(self.seed[0])
                ir=list(n.h['ir_baseline'])
                ir[channel]=min(4095,ir[channel]+raw)
                self.assertGreater(n.tick(n.time+.05,self.seed[2]['odom'],ir)[0],0.)
                self.assertEqual(n.state,'drive')
        n=self.n
        self.assertNotEqual(n.arbitrate([0,0,300,300,0,1300],[False]*6,.85,0.,0.,.04,0.,.04),(0.,0.))
        self.assertEqual(n.mode,'seek_opening')
