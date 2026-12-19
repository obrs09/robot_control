"""Replay real X observations on a fake clock with no ROS or SSH."""
from unittest import TestCase
from unittest.mock import patch
from types import SimpleNamespace
from contextlib import redirect_stdout
from io import StringIO
import gzip,json,threading
import warmup
from field import setup,ROOT
from navigation import Navigator,ZERO
from survey import configure
from panels import load
from straight import load_start
from safety import valid
from robot import Lease


class Warm(TestCase):
    def run_hold(self,case='normal',index=-1):
        f,h,r=setup()
        configure(h,r,None)
        nav=Navigator(f,h,r,trial=True,straight=load_start(ROOT/'config'),panels=load())
        files=sorted((ROOT/'evidence/return434').glob('*/robot.jsonl.gz'))
        with gzip.open(files[index]) as fh:
            rows=[]
            for q in map(json.loads,fh):
                if q['event']=='sample':rows.append(q)
                if len(rows)>=24:break
        base=rows[0]
        data=dict(odom=base['odom'],of=base['odom_frames'],tag=None)
        sent=[]
        lease=Lease(h,sent.append)
        node=SimpleNamespace(count_publishers=lambda name:1,count_subscribers=lambda name:1)
        now=100.
        start=now
        lease.beat=now
        rec=[]
        def record(kind,*args,**kw):rec.append((kind,kw))
        def spin(until):
            nonlocal now
            now=max(now,until)
            t=now-start
            i=round(t/.05)
            q=rows[min(i,20)]
            if case!='link' or t<2:lease.beat=now
            if case=='stop' and t>=2:lease.halt('E-stop')
            data.update(ot=now,bt=now,camera=now,os=q['odom_stamp_ns'],flags=q['flags'],raw=q['ir'])
            if case=='motion' and t>=2:data['odom']=[.025,0.,0.,0.,0.]
            if i<=20 and i!=data.get('last') and q['tag']:
                data['tag']=(q['tag'][0],q['tag'][1:3],q['tag'][3])
                data['last']=i
            if i>20 and (case!='stale' or t>7.):
                q=rows[0]['tag']
                data['tag']=(q[0],q[1:3],.09)
            if t>=5. and lease.armed.is_set() and not data.get('pressed'):
                data['pressed']=True
                lease.go.set()
            if case=='stale' and t>8. and lease.armed.is_set():lease.go.set()
            if t>9.:raise AssertionError((rec[-3:],nav.state))
        output=StringIO()
        with patch('robot.clock',lambda:now),patch('warmup.camera_observation',lambda h,k,xy,age:(k,*xy,age)),redirect_stdout(output):
            offset=warmup.standby(nav,lease,data,node,[],[],lambda:now,spin,lambda a:a,record)
        self.assertTrue(sent and all(c==ZERO for c in sent))
        self.assertEqual(nav.state,'drive')
        self.assertFalse(lease.armed.is_set())
        self.assertEqual(output.getvalue().count('MOBILE_WAIT_FOR_GO'),2 if case=='stale' else 1)
        self.assertLess(offset,2.)
        self.assertGreaterEqual(now-start,8 if case=='stale' else 5)
        q=rows[21]
        cmd=nav.tick(offset+.015,q['odom'],q['ir'],q['flags'],ir_stamp=offset+.01,
                       odom_stamp_ns=q['odom_stamp_ns'],odom_frames=q['odom_frames'],previous_cmd=ZERO)
        self.assertTrue(valid(h,cmd))
        self.assertGreater(cmd[0],0)

    def test_ready_and_one_enter(self):
        for index in (0,1):self.run_hold(index=index)
    def test_stale_go_not_reused(self):self.run_hold('stale')
    def test_interlocks(self):
        for case,expected in [('motion','moved'),('link','SSH lease expired'),('stop','E-stop')]:
            with self.assertRaisesRegex(RuntimeError,expected):self.run_hold(case)
