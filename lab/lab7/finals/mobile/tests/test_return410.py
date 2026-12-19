import unittest,json
from copy import deepcopy
from field import ROOT,setup
from straight import load_start
from survey import configure
from navigation import Navigator
from snapshots import step

class ReturnJunction(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        folder=ROOT/'evidence/b49'
        f,h,r=setup(folder/'config')
        prior=load_start(folder/'config')
        configure(h,r,prior)
        n=Navigator(f,h,r,trial=True,straight=prior)
        rows=[row for row in map(json.loads,(folder/'robot.jsonl').read_bytes().splitlines()) if row['event']=='sample']
        for i,row in enumerate(rows):
            if n.state=='drive' and n.i==7:
                cls.initial,cls.tail=n,rows[i:]
                break
            cmd=step(n,row)
            assert all(abs(v-w)<1.e-7 for v,w in zip(cmd,row['cmd']))
            assert n.state==row['state']
        assert n.loop_anchor and n.loop_anchor[-1]=='2'

    def test_revisit(self):
        n=deepcopy(self.initial)
        pose=n.pose
        for row in self.tail:
            v,w=step(n,row)
            if v:
                self.assertLess(w,0)
                self.assertEqual(n.leg_fixes,1)
                self.assertLess(n.time-n.enter,2.)
                self.assertLess(abs(n.x-pose[0])+abs(n.y-pose[1]),.001)
                self.assertEqual(n.events[-1]['reason'],'return junction verified')
                self.assertEqual(len(n.events[-1]['verification']),3)
                self.assertLess(max(map(max,n.events[-1]['verification'])),5)
                return
        self.fail('No recovery')

    def test_no_release_with_bad_evidence(self):
        for case in ['lost','depth','wrong','unverified','unstable','no inbound anchor','impossible']:
            n=deepcopy(self.initial)
            if case=='no inbound anchor':n.loop_anchor=None
            i=0
            for row in deepcopy(self.tail):
                if row['tag']:
                    i+=1
                    if case=='lost' or (case=='unverified' and i>6): row['tag']=None
                    if case=='depth':row['tag'][1]-=.28
                    if case=='wrong':row['tag'][0]='5'
                    if case=='unstable' and i%2:row['tag'][2]-=.06
                    if case=='impossible':row['tag'][2]-=.105
                self.assertEqual(step(n,row),(0.,0.),case)
            self.assertEqual(n.state,'replan',case)

    def test_survey_only(self):
        _,h,r=setup()
        self.assertEqual(h['max_v'],json.loads((ROOT/'config/hardware.json').read_bytes())['max_v'])
        expected=min(h['max_v'],h['speeds']['survey_cruise_mps'])
        configure(h,r,None)
        self.assertEqual(h['max_v'],expected)
        self.assertEqual(self.initial.h['max_v'],.040)
        self.assertEqual(r['dwell_s'],dict(A=30,B=30,C=30))
        r['survey_wait_at_stations']=False
        configure(h,r,None)
        self.assertFalse(any(r['dwell_s'].values()))

