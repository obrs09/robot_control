import io
import json
import math
from pathlib import Path
import tarfile
import unittest
import tempfile
import subprocess
import sys

from field import ROOT,setup
from navigation import Navigator
from straight import load_start
from replay import compare, translate_pose
from run import bundle
from visual import Fusion

class Field34(unittest.TestCase):
    def test_prior_fault_pose_is_no_longer_a_terminal_condition(self):
        sample=[q for q in map(json.loads,(ROOT/'evidence/latest/robot.jsonl').read_bytes().splitlines())
                if q['event']=='sample'][-1]
        n=Navigator(*setup(),straight=load_start(ROOT/'config'))
        n.i=1
        n.reset_leg()
        n.state='drive'
        n.leg_fixes=sample['leg_fixes']
        n.x,n.y,n.yaw=translate_pose(sample['pose'],'legacy',n.field.frame)
        cmd=n.tick(0,sample['odom'],sample['ir'],sample['flags'])
        self.assertAlmostEqual(n.map_gap,.0089673947066902)
        self.assertEqual(n.state,'drive')
        self.assertLess(cmd[1],0.)   # correct heading towards the centre
        self.assertEqual(n.tick(.05,sample['odom'],[0]*6,contact=True),(0.,0.))
        self.assertEqual(n.reason,'physical bumper')

    def test_release_is_clocked_by_sensor_not_timer(self):
        n=Navigator(*setup())
        for i in range(3):
            n.tick(.05*i,[0.]*5,[6,3,4,0,3,180],ir_stamp=.05*i)
        self.assertEqual(n.mode,'escape_left')
        for i,stamp in enumerate([.2,.3,.3,.3]):
            n.tick(.2+.05*i,[0.]*5,[6,3,4,0,3,4],ir_stamp=stamp)
        self.assertEqual(n.mode,'escape_left')
        n.tick(.4,[0.]*5,[6,3,4,0,3,4],ir_stamp=.4)
        self.assertEqual(n.mode,'track')

    def test_recorded_steering_and_pose_ablations(self):
        data=ROOT/'evidence/latest/robot.jsonl'
        metrics=compare(data)['steering_only']
        self.assertEqual(metrics['old_escape_left'],654)
        self.assertLess(metrics['new_below_trigger'],metrics['old_below_trigger']/4)
        a,b=[Navigator(*setup(),trial=True,straight=load_start(ROOT/'config')) for _ in range(2)]
        for q in map(json.loads,data.read_bytes().splitlines()):
            if q['event']!='sample':continue
            if q['control_s']>25:break
            for n,ir in [(a,q['ir']),(b,b.h['ir_baseline'])]:
                n.tick(q['control_s'],q['odom'],ir,q['flags'],False,q['tag'],ir_stamp=q['ir_stamp'])
            self.assertEqual(a.pose,b.pose)
            self.assertEqual(a.filter.X,b.filter.X)
        self.assertGreater(a.filter.count,40)

    def test_payload_is_self_contained(self):
        with tempfile.TemporaryDirectory() as d:
            with tarfile.open(fileobj=io.BytesIO(bundle())) as archive:
                for member in archive:
                    if member.name.startswith('vendor/'):continue
                    p=Path(d)/member.name
                    p.parent.mkdir(exist_ok=True,parents=True)
                    p.write_bytes(archive.extractfile(member).read())
            subprocess.run([sys.executable,'-B','-c',
                'import robot, visual, navigation, field; navigation.Navigator(*field.setup())'],
                cwd=d,check=True)

    def test_duplicate_and_impossible_measurements(self):
        f,h,r=setup()
        n=Navigator(f,h,r)
        v=n.filter
        v.advance(.1,0.,0.)
        self.assertTrue(v.observe(.1,'3',3.19,.02))
        initial=v.X[:]
        self.assertFalse(v.observe(.1,'3',3.19,.02))
        self.assertFalse(v.observe(.2,'3',1.,.02))
        self.assertEqual(v.X,initial)

