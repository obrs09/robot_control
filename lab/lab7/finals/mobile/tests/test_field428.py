import unittest,json
from math import dist,degrees
from copy import deepcopy
from tempfile import TemporaryDirectory
from pathlib import Path
from shutil import copytree
from types import SimpleNamespace
from crossing428 import recorded,ss,sample,setup,configure,Navigator,load,load_start,ROOT
from recovery import TouchInput,BACK,ZERO

class RealTurn(unittest.TestCase):
    def test_already_aligned(self):
        n,cmd,i=recorded()
        self.assertEqual(i+1,4664)
        self.assertEqual(cmd,ZERO)
        e=n.events[-1]
        self.assertAlmostEqual(degrees(e['route_error_rad']),1.289,places=3)
        self.assertEqual(len(e['verification']),7)
        self.assertFalse(n.leg_fixes)
        for j in range(i+1,i+40):
            cmd=sample(n,ss[j],cmd)
            if cmd!=ZERO:break
        self.assertEqual(j+1,4680)
        self.assertGreater(cmd[0],0.)
        self.assertGreater(n.last_exposure,n.enter)
        self.assertEqual(n.vision,'accepted')
        self.assertEqual(n.leg_fixes,1)

    def test_exact_clearance(self):
        with TemporaryDirectory() as td:
            cfg=Path(td)/'config'
            copytree(ROOT/'config',cfg)
            p=cfg/'route.json'
            r=json.loads(p.read_bytes())
            for l in r['legs'][:2]:l['to'][1]=1.13
            p.write_text(json.dumps(r))
            f,h,r2=setup(cfg)
            self.assertEqual(r2['legs'][0]['length'],1.13)
            self.assertAlmostEqual(f.clear(-1.,1.13)-h['radius'],.035)
            for l in r['legs'][:2]:l['to'][1]=1.129999
            p.write_text(json.dumps(r))
            with self.assertRaisesRegex(ValueError,'Leg 2 too close'):setup(cfg)

class BumperRelease(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        p=ROOT/'evidence/field427A'
        f,h,r=setup(p/'config')
        prior=load_start(p/'config')
        configure(h,r,prior)
        n=Navigator(f,h,r,straight=prior,trial=True,panels=load(p/'config'))
        cmd=None
        for q in (row for row in map(json.loads,(p/'robot.jsonl').read_bytes().splitlines()) if row['event']=='sample'):
            cmd=sample(n,q,cmd)
            assert q['state']==n.state and dist(cmd,q['cmd'])<1e-7
            n.events.clear()
        assert n.state=='dock_back' and cmd==BACK and q['touch']=='both'
        cls.seed=n,q
    def setUp(self):
        self.n,self.q=deepcopy(self.seed)
        self.touch=TouchInput()
        self.touch.down='both'
        self.errors=[]
        self.sent=[]
        self.lease=SimpleNamespace(halt=self.errors.append,send=self.sent.append,output=BACK)
    def edge(self,side):
        self.touch.update(side,True,self.lease,self.n,self.q['odom'],0.)
    def step(self,side):
        self.edge(side)
        self.assertFalse(self.errors)
        t=self.n.time+.05
        return self.n.tick(t,self.q['odom'],self.q['ir'],self.q['flags'],ir_stamp=t,touch=self.touch.take())
    def test_partial_release(self):
        for side in ('left','right'):
            self.setUp()
            self.assertEqual(self.step(side),BACK)
            self.assertEqual(self.n.station_contact['held'],side)
            self.assertEqual(self.step(None),ZERO)
            self.assertEqual(self.sent[-1],ZERO)
            self.assertEqual(self.n.state,'dock_clear')
    def test_new_press_even_between_ticks(self):
        for seq in [('left','both'),('right','left'),(None,'both'),('left',None,'left')]:
            self.setUp()
            for side in seq:self.edge(side)
            self.assertEqual(self.errors,['repeat station contact'])
    def test_no_switch_swap_at_controller(self):
        self.step('right')
        t=self.n.time+.05
        cmd=self.n.tick(t,self.q['odom'],self.q['ir'],self.q['flags'],ir_stamp=t,touch='left')
        self.assertEqual(cmd,ZERO)
        self.assertEqual(self.n.state,'fault')

