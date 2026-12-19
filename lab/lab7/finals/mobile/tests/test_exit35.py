"""Replay to the first changed command, then test the stationary gate in isolation."""
import copy
import json
import math
import unittest
from field import setup, ROOT
from navigation import Navigator
from straight import load_start
from survey import configure

def step(n,x,tag):
    return n.tick(x['control_s'],x['odom'],x['ir'],x['flags'],False,tag,ir_stamp=x['ir_stamp'])

def setup_exit():
    source=ROOT/'evidence'/'exit_a'
    cfg=source/'config'
    f,h,r=setup(cfg)
    g=load_start(cfg)
    configure(h,r,g)
    n=Navigator(f,h,r,trial=True,straight=g)
    rows=[q for q in map(json.loads,(source/'robot.jsonl').read_bytes().splitlines()) if q['event']=='sample']
    from snapshots import load
    n=load('exit_a')
    for i,x in enumerate(rows):
        if x['control_s']==n.time and x['leg']==6 and x['state']=='drive':
            return n,rows[i+1:]
    raise AssertionError('No A exit')

class StationExit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.start,cls.rows=setup_exit()

    def test_release_after_four_real_views(self):
        n=copy.deepcopy(self.start)
        count=0
        for x in self.rows:
            count+=int(x['tag'] is not None)
            cmd=step(n,x,x.get('tag'))
            if cmd!=(0.,0.):
                self.assertEqual(count,4)
                self.assertGreater(cmd[0],0.)
                self.assertTrue(n.filter.fixed_yaw)
                self.assertEqual(n.filter.X[6],0.)
                self.assertEqual(n.filter.P[6],[0.]*len(n.filter.X))
                self.assertLess(n.time-n.enter,1.)
                self.assertEqual(n.leg_fixes,1)
                self.assertLess(max(n.filter.scores),5.)
                self.assertGreater(n.events[-1]['prior_scores'][1],5.)
                return
        self.fail('Failed to recover')
    def test_fail_closed(self):
        for failure in ('absent','wrong tag','depth','bearing','stale','three only','duplicate','inconsistent'):
            n=copy.deepcopy(self.start)
            count=0
            first=None
            for x in self.rows:
                tag=copy.copy(x['tag'])
                if tag:
                    count+=1
                    first=first or x['control_s']-tag[3]
                    if failure=='absent' or (failure=='three only' and count>3):tag=None
                    elif failure=='wrong tag':tag[0]='4'
                    elif failure=='depth':tag[1]+=.60
                    elif failure=='bearing':tag[2]+=.50
                    elif failure=='stale':tag[3]=.6
                    elif failure=='duplicate':tag[3]=x['control_s']-first
                    elif failure=='inconsistent':tag[1]+=.022 if count%2 else -.022
                self.assertEqual(step(n,x,tag),(0.,0.),failure)
                if n.state in ('replan','fault'):break
            self.assertFalse(n.filter.fixed_yaw,failure)
            self.assertEqual(n.state,'replan',failure)

    def test_motion_invalidates_evidence(self):
        n=copy.deepcopy(self.start)
        for x in self.rows:
            if len(n.exit_views)==3:
                x=copy.deepcopy(x)
                x['odom'][4]=.15
                self.assertEqual(step(n,x,x['tag']),(0.,0.))
                self.assertFalse(n.exit_views)
                return
            step(n,x,x['tag'])
        self.fail('No evidence')

    def test_contact_overrides_recovery(self):
        n=copy.deepcopy(self.start)
        for x in self.rows:
            if x['tag'] and len(n.exit_views)==3:
                self.assertEqual(n.tick(x['control_s'],x['odom'],x['ir'],x['flags'],True,x['tag']),(0.,0.))
                self.assertEqual(n.reason,'physical bumper')
                return
            step(n,x,x['tag'])
        self.fail('No evidence')

