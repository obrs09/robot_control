"""Exercise the failed survey, including recovery independently of the new turn."""
import math
import json
import unittest
from copy import deepcopy
from west_check import initial,src,approach
from field import wrap

class WestApproach(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=initial()
        cls.last=[x for x in map(json.loads,(src/'robot.jsonl').read_bytes().splitlines())
                  if x['event']=='sample'][-1]

    def test_brake_prevention(self):
        n,cmd,q,_=self.seed
        self.assertAlmostEqual(n.time,110.850856529)
        self.assertEqual(q['cmd'],[0.,.38])
        self.assertGreater(cmd[0],0.)
        self.assertTrue(0<cmd[1]<.20)
        self.assertGreater(n.steering_limit['requested'],.16)
        self.assertLessEqual(n.steering_limit['target'],.12)
        for delay in [1,4]:
            for gain in [1,9]:
                res=approach(self.seed,delay,gain,1.6)
                self.assertTrue(res['success'],res)

    def snapshot(self):
        # Independent cold injection of V3.5's final pose. No assumption
        # that the revised commands would have produced the old trajectory.
        n=deepcopy(self.seed[0])
        q=self.last
        n.x,n.y,n.yaw=q['pose']
        n.prev=tuple(q['odom'][:3])
        n.range_guard=tuple(q['guarded_approach'])
        n.last_support=n.range_guard[0]
        n.path_s=n.last_support+q['unsupported_m']
        n.uncertainty=q['uncertainty']
        n.turn_scale=q['turn_scale']
        n.time=q['control_s']
        return n

    def test_realign_with_measured_overshoot(self):
        n=self.snapshot()
        q=self.last
        od=list(q['odom'])
        self.assertEqual(n.tick(n.time,od,q['ir'],q['flags']),(0.,0.))
        self.assertEqual(n.state,'realign')
        budget=n.range_guard
        cmd=(0.,0.)
        for i in range(120):
            od[3]=0.
            od[4]=.5*(od[4]+cmd[1])
            od[2]=wrap(od[2]+od[4]*.05)
            cmd=n.tick(n.time+.05,od,q['ir'],q['flags'])
            self.assertEqual(n.range_guard,budget)
            if cmd[0]>0:break
            self.assertEqual(cmd[0],0.)
            self.assertNotEqual(n.state,'fault',n.reason)
        self.assertGreater(cmd[0],0.)
        self.assertEqual(n.state,'drive')
        self.assertLessEqual(abs(n.errors()[2]),math.radians(2.25))
        self.assertEqual(n.i,1)

    def test_guard_retries_except_hardware(self):
        q=self.last
        for failure in ('contact','range','cross','uncertainty','repeat','jump','ir'):
            n=self.snapshot()
            od=list(q['odom'])
            raw=list(q['ir'])
            if failure=='range': n.path_s+=.20
            if failure=='cross': n.shift(0.,.04)
            if failure=='uncertainty': n.uncertainty=.043
            if failure=='repeat': n.realign_used=True
            if failure=='jump': od[2]+=.5
            if failure=='ir': raw[2]=1000
            self.assertEqual(n.tick(n.time,od,raw,contact=failure=='contact'),(0.,0.))
            if failure=='ir':
                self.assertEqual(n.state,'realign')
                continue
            self.assertEqual(n.state,'fault' if failure in ('contact','jump') else 'replan',failure)
            self.assertEqual(n.tick(n.time+.05,od,q['ir']),(0.,0.))

    def test_symmetric_escape_and_rate_limiter(self):
        for side in (-1,1):
            n=self.snapshot()
            z=[0.]*6
            z[0 if side<0 else 5]=180.
            n.ir_stamp=n.time
            cmd=n.steer(z,[False]*6,.14,0.,0.,.04,0.)
            self.assertGreater(cmd[1]*side,0.)
            self.assertGreater(cmd[0],0.)
            cmd=n.steer(z,[False]*6,.14,0.,.098*side,.04,.36*side)
            self.assertLess(cmd[1]*side,0.)
            self.assertGreater(cmd[0],0.)

