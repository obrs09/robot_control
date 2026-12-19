"""Actual field prefixes and adverse inputs at the recovery boundary."""
from copy import deepcopy
import threading,unittest
from unittest.mock import patch
from finals430 import prefix,drive
from robot import Lease,RunLog,ZERO
from field import setup
import run,io,tarfile

class Finals(unittest.TestCase):
    def test_payload(self):
        with tarfile.open(fileobj=io.BytesIO(run.bundle()),mode='r:gz') as a:
            self.assertIn('deadline.py',a.getnames())

    def test_departure_exact_failure(self):
        n,cmd,ss,end=prefix('departure')
        self.assertEqual(len(ss),5720)
        self.assertEqual(end['reason'],'uncommanded translation during departure')
        self.assertTrue(n.pivot_review)
        self.assertTrue(.018<n.pivot_peak<.0181)
        self.assertEqual(cmd,(0.,.38))
        self.assertEqual(n.state,'turn')
        self.assertEqual(n.travel,0.)
        self.assertGreater(n.pivot_trace['path_m'],n.pivot_peak)

    def test_real_motion_hazards(self):
        saved,cmd,ss,end=prefix('departure')
        for x,v,bump in ((.010,0.,None),(0.,.10,None),(0.,0.,'left')):
            n=deepcopy(saved)
            o=list(ss[-1]['odom']);o[0]+=x;o[3]=v
            self.assertEqual(n.tick(n.time+.1,o,n.h['ir_baseline'],touch=bump,previous_cmd=cmd),ZERO)
            self.assertEqual(n.state,'fault')

    def test_both_reach_finish_after_simulated_feedback(self):
        for label in ('departure','watchdog'):
            for k in range(15,20):
                with self.subTest(label=label,k=k):
                    r=drive(label,k)
                    self.assertTrue(r['done'],r)
                    self.assertFalse(r['contact'])
                    if label=='watchdog':
                        self.assertGreater(r['first_forward_s'],r['verified_s'])
                    else:self.assertGreater(r['peak_m'],.018)

    def lease(self):
        n,cmd,ss,end=prefix('watchdog')
        self.assertEqual(len(ss),4722)
        self.assertTrue(.50<end['course_s']-n.time<.52)
        sent=[]
        l=Lease(n.h,sent.append)
        l.beat=10.
        with patch('robot.clock',return_value=10.):
            self.assertEqual(l.send(cmd,started=10.,odom=10.,bumper=10.,nav=n),cmd)
        l.supervise(10.25)
        self.assertEqual(sent[-1],cmd)
        l.supervise(10.28)
        self.assertEqual(sent[-1],ZERO)
        self.assertIsNotNone(l.pause)
        return l,n,sent

    def test_hold_cannot_replay_old_command(self):
        l,n,sent=self.lease()
        self.assertIsNone(l.hold(10.5,n,10.45,10.45,True))
        l.beat=10.49
        self.assertIsNone(l.hold(10.5,n,10.45,10.25,True))
        event=l.hold(10.5,n,10.45,10.45,True)
        self.assertTrue(event)
        with patch('robot.clock',return_value=10.51):
            self.assertEqual(l.send((.08,0.),started=10.49,odom=10.45,bumper=10.45,nav=n),ZERO)
        self.assertEqual(sent[-1],ZERO)
        l.halt('E-stop')
        self.assertFalse(l.release(event,10.52,10.45,10.45,True))

    def test_hard_faults_remain_latched(self):
        for cause in ('missed beat','long stall','graph','repeat','collision'):
            l,n,sent=self.lease()
            if cause!='missed beat':l.beat=10.5
            if cause in ('long stall','missed beat'):l.supervise(10.81)
            if cause=='graph':l.hold(10.5,n,10.48,10.48,False)
            if cause=='repeat':
                l.hold(10.5,n,10.48,10.48,True)
                l.supervise(10.78)
            if cause=='collision':l.halt('physical bumper during watchdog')
            self.assertTrue(l.reason,cause)
            self.assertEqual(sent[-1],ZERO)

    def test_missing_tag_never_authorizes_motion(self):
        r=drive('watchdog',15,'3')
        self.assertIsNone(r['first_forward_s'])
        self.assertIsNone(r['verified_s'])
        self.assertEqual(r['state'],'fault')
        self.assertFalse(r['contact'])

    def test_slow_storage_is_not_the_control_thread(self):
        gate=threading.Event();started=threading.Event()
        class Output:
            values=[]
            def write(self,s):
                started.set();gate.wait(2);self.values.append(s)
            def close(self):pass
        out=Output()
        l=Lease(setup()[1],lambda v:None)
        log=RunLog(out,l)
        try:
            log.put('one',False);self.assertTrue(started.wait(1.))
            log.put('two',False)
            self.assertFalse(out.values)
        finally:
            gate.set();log.close()
        self.assertEqual(out.values,['one\n','two\n'])
        self.assertFalse(l.reason)

