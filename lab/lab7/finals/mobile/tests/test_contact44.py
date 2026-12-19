from copy import deepcopy
import unittest
from unittest.mock import patch
from contact_check import seeds,run
from robot import Lease
from recovery import TouchInput,BACK,ZERO
from safety import valid

class Contact44(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pre,cls.seed=seeds()

    def setUp(self):
        self.n,self.hit=deepcopy(self.seed)
        self.n.events=[]
        self.sent=[]
        self.l=Lease(self.n.h,self.sent.append)
        self.l.beat=self.n.time
        self.l.output=(.04,-.02)
        self.q=TouchInput()

    def touch(self,side,age=.02):
        self.q.update(side,True,self.l,self.n,self.hit['odom'],age)

    def step(self):
        n=self.n
        t=n.time+.10
        od=self.hit['odom'][:3]+[0.,0.]
        cmd=n.tick(t,od,self.hit['raw'],self.hit['flags'],ir_stamp=t,touch=self.q.take())
        self.l.beat=t
        with patch('robot.clock',return_value=t):
            return self.l.send(cmd,started=t,odom=t,bumper=t,nav=n)

    def test_stop_then_only_allow_qualified_reverse(self):
        self.touch('right')
        self.assertEqual(self.sent[-1],ZERO)
        self.assertFalse(self.l.reason)
        self.assertEqual(self.step(),ZERO)
        self.assertEqual(self.n.state,'relief_brake')
        for _ in range(2):
            self.touch('right')
            self.assertEqual(self.step(),ZERO)
        self.assertEqual(self.n.state,'relief_back')
        self.touch('right')
        self.assertEqual(self.step(),BACK)
        self.touch('left')
        self.assertEqual(self.sent[-1],ZERO)
        self.assertTrue(self.l.reason)
        self.assertEqual(self.step(),ZERO)

    def test_release_before_control_tick_is_not_lost(self):
        self.touch('right')
        self.touch(None)
        self.assertEqual(self.step(),ZERO)
        self.assertEqual(self.n.state,'relief_brake')
        self.assertEqual(self.n.relief['side'],'right')
        self.assertIsNone(self.q.take())

    def test_unknown_or_unverified_reverse_is_forbidden(self):
        self.assertFalse(valid(self.n.h,BACK))
        self.assertEqual(self.l.send(BACK,nav=self.n),ZERO)
        self.assertEqual(self.l.reason,'invalid command')
        self.n.trail.clear()
        self.assertEqual(self.n.tick(self.n.time+.05,self.hit['odom'],self.hit['raw'],touch='right'),ZERO)
        self.assertEqual(self.n.state,'fault')

    def test_no_automatic_motion_on_unsafe_hits(self):
        for case in ['both','no_odom','fast','turn','old','reverse','estop']:
            self.setUp()
            if case=='fast':self.l.output=(.08,0.)
            if case=='turn':self.n.state='turn'
            if case=='reverse':self.l.output=BACK
            if case=='estop':self.l.halt('E-stop')
            self.q.update('both' if case=='both' else 'right',case!='old',self.l,self.n,
                          None if case=='no_odom' else self.hit['odom'],.05)
            self.assertTrue(self.l.reason,case)
            self.assertEqual(self.sent[-1],ZERO)

    def test_mirrored_turn_and_stale_heartbeat(self):
        for side,sign in [('left',-1),('right',1)]:
            self.setUp()
            if side=='left':self.hit['raw']=self.hit['raw'][::-1]
            self.touch(side)
            self.step()
            self.assertEqual(self.n.relief['sign'],sign)
            self.touch(None)
            self.step()
            self.step()
            self.assertEqual(self.n.state,'relief_back')
            t=self.n.time
            with patch('robot.clock',return_value=t+.05):
                self.l.beat=t-2
                self.assertEqual(self.l.send(BACK,started=t,odom=t,bumper=t,nav=self.n),ZERO)
                self.assertIn('lease',self.l.reason)

    def test_measured_rollout_and_guard_cases(self):
        for delay in (1,4):
            self.assertTrue(run(self.pre,delay,75)['success'])
            result=run(self.seed,delay,75)
            self.assertTrue(result['success'],result)
            self.assertTrue(.022<=result['reverse_m']<.036)
            self.assertGreater(result['progress_m'],.20)
        for case in ('held','stuck'):
            r=run(self.seed,2,75,case)
            self.assertEqual(r['phases'][-1],'fault',case)
            self.assertNotIn('relief_forward',r['phases'])
        # This case injects a light value only, without a physical wall.
        reflection=run(self.seed,2,75,'reflection')
        self.assertTrue(reflection['success'])
        self.assertFalse(reflection['rehit'])
        r=run(self.seed,2,55)
        self.assertTrue(r['rehit'])
        self.assertEqual(r['phases'][-1],'fault')

