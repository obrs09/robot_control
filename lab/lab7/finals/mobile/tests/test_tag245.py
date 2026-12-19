import unittest
from copy import deepcopy
from tag2_check import replay
from snapshots import load,step

class Steering46(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed,cls.frame,cls.report=replay()

    def test_active_pass_preempts_optional_view(self):
        d=self.report
        self.assertEqual(d['contact_events'],0)
        self.assertEqual(d['trigger']['fixes'],241)
        self.assertEqual(d['trigger']['old'],[0.,0.])
        for case in ('trigger','isolated_last_steering'):
            self.assertGreater(d[case]['new'][0],0.)
            self.assertGreater(d[case]['new'][1],0.)
        self.assertGreater(d['forced_old_feedback']['fixes'],241)
        self.assertEqual(d['forced_old_feedback']['state'],'replan')
        self.assertEqual(d['forced_old_feedback']['reason'],'drive stalled')

    def test_all_light_switch_patterns_remain_motion(self):
        for mask in range(64):
            for raw in (0,180,4095):
                n=deepcopy(self.seed)
                n.ir_stamp+=.1
                flags=[bool(mask & (1<<k)) for k in range(6)]
                cmd=n.arbitrate([raw if bit else 0 for bit in flags],flags,*n.errors(),.04,0.,.04)
                self.assertNotEqual(cmd,(0.,0.),(mask,raw))
                self.assertEqual(n.state,'drive')

    def test_obstacle_and_real_contact_are_separate(self):
        n,x=load('contact43')
        cmd=step(n,x)
        self.assertGreater(cmd[0],0.)
        self.assertGreater(cmd[1],0.)
        self.assertEqual(n.tick(n.time+.05,x['odom'],x['ir'],x['flags'],contact=True),(0.,0.))
        self.assertEqual(n.reason,'physical bumper')

