"""Ablation checks deliberately hold the camera and wheel inputs fixed."""
from pathlib import Path
import tempfile
import json
import math
import unittest
from navigation import Navigator
from field import setup,ROOT
from straight import load_start
from replay import compare
from survey import build
from safety import check

def make():
    return Navigator(*setup(),straight=load_start(ROOT/'config'))

class Role(unittest.TestCase):
    def test_tag6_window(self):
        q=compare(ROOT/'evidence'/'robot.jsonl')['tag6_window']
        self.assertEqual(q['max_pose_difference'],0.)
        self.assertAlmostEqual(q['wheel_m'],q['recorded_ir']['progress_m'],delta=.0002)
        self.assertAlmostEqual(q['recorded_ir']['remaining_m'],.080,delta=.001)
        self.assertEqual(q['recorded_ir']['state'],'drive')
        self.assertGreater(q['recorded_ir']['cmd'][0],0.)
        self.assertGreater(q['recorded_progress_m']-q['wheel_m'],.077)

    def test_ir_cannot_move_pose_or_turn_point(self):
        for raw in ([6,3,4,0,3,4],[30,14,32,12,19,9],[6,11,8,1,6,180],[300,4,6,2,4,6]):
            n=make()
            n.i=2
            n.reset_leg()
            n.x,n.y,n.yaw=-2.77,-.505,-math.pi/2
            n.state='drive'
            n.leg_fixes=8
            for i in range(58):
                n.tick(.05*i,[0,-.002*i,0,.04,0],raw,ir_stamp=.05*i)
                self.assertAlmostEqual(n.y,-.505-.002*i)
                self.assertAlmostEqual(n.x,-2.77)
                self.assertAlmostEqual(n.yaw,-math.pi/2)
                if i<54:self.assertEqual(n.state,'drive')
            self.assertEqual(n.state,'settle')
            self.assertFalse(n.scale_samples)
            self.assertEqual(n.last_support,0.)
            self.assertGreater(n.uncertainty,.018)

    def test_obstacle_direction_and_quiet_track(self):
        def command(raw):
            n=make()
            return n.tick(0,[0]*5,raw)
        self.assertLess(command([300,3,4,0,3,4])[1],0)
        self.assertGreater(command([6,3,4,0,3,180])[1],0)
        self.assertEqual(command([6,3,4,0,3,4]),command([28,10,7,2,12,11]))

    def test_safety(self):
        n=make()
        self.assertEqual(n.tick(0,[0]*5,[0]*6,contact=True),(0,0))
        self.assertEqual(n.tick(1,[0]*5,[0]*6),(0,0))
        self.assertEqual(n.reason,'physical bumper')
        n=make()
        n.state='turn'
        self.assertEqual(n.tick(0,[0]*5,[1200,679,57,39,13,3]),(0.,0.))
        self.assertNotEqual(n.state,'fault')
        self.assertIn('lease',check(n.h,2,0,2,2,True))
        self.assertIn('bumper',check(n.h,2,2,2,0,True))
        self.assertEqual(check(n.h,2,2,2,2,True,'E-stop'),'E-stop')

    def test_survey_map_has_no_ir_points(self):
        import shutil
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)
            shutil.copytree(ROOT/'evidence'/'config',p/'config')
            shutil.copy(ROOT/'evidence'/'robot.jsonl',p/'robot.jsonl')
            q=build(p/'robot.jsonl')
            self.assertNotIn('ir_observations',q)
            self.assertEqual(q['contacts'],[])
            self.assertFalse(q['completed'])

