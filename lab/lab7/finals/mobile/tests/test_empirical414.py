import unittest,io,tarfile,json
from math import pi
from pathlib import Path
from empirical import model,Plant,drive
from panels import load,calibrate,normalize
from field import ROOT,setup
from navigation import Navigator
import run


class Empirical(unittest.TestCase):
    def test_archive_contains_calibration_but_not_logs(self):
        with tarfile.open(fileobj=io.BytesIO(run.bundle())) as a:
            self.assertIn('panels.py',a.getnames())
            self.assertIn('config/observations.json',a.getnames())
            self.assertFalse(any('recordings' in p for p in a.getnames()))

    def test_measured_pulses(self):
        f,h,r=setup()
        n=Navigator(f,h,r,trial=True,panels=load())
        self.assertEqual(n.trim(.06),(0.,-.245))
        self.assertAlmostEqual(n.kick_until,.15)
        self.assertLessEqual(n.kick_until*abs(n.kick_speed),.064)
        self.assertTrue(all(abs(x)<.0035 for x in model()['pulses']['0.205/1']))

    def test_training_isolation(self):
        f,_,r=setup()
        m=model()
        cold={p['run'] for p in m['profiles'] if p['part']=='test'}
        trained=calibrate(m,f,r)
        self.assertEqual(len(cold),5)
        self.assertFalse(cold.intersection(trained['source']))
        self.assertEqual(trained,load())

    def test_recording_identity(self):
        runs=json.loads((ROOT/'recordings/manifest.json').read_bytes())['runs']
        self.assertEqual(len(runs),len({q['sha256'] for q in runs.values()}))
        self.assertEqual(sum(q['samples'] for q in runs.values()),model()['total_samples'])
        self.assertEqual(sum(bool(q.get('timestamped')) for q in runs.values()),len(model()['profiles']))

    def test_unseen_panel_no_calibration(self):
        _,h,_=setup()
        tag=('5',1.2,.08,.12)
        self.assertEqual(normalize(tag,load(),h),tag)
        self.assertEqual(normalize(None,load(),h),None)
        self.assertNotIn('5',model()['tag_count'])

    def test_blocked_sight_and_geometry(self):
        f,h,r=setup()
        b=Plant(0,f,h,r)
        for i in range(15):self.assertIsNone(b.camera(i,'4'))
        self.assertFalse(b.events['4'])
        b.yaw=pi/2
        b.quiet=[b.quiet[0]]
        b.x=-2.77;b.y=-.47
        b.yaw=-pi/2
        far=b.light()[0]
        b.y=-.67
        near=b.light()[0]
        self.assertGreater(near[2],far[2])
        for i in range(15):self.assertEqual(near,b.light()[0])
        b.y=-.71
        b.advance((0.,0.))
        self.assertTrue(b.hit)

    def test_budget_and_filter_isolation(self):
        f,h,r=setup()
        n=Navigator(f,h,r,trial=True,panels=load())
        self.assertEqual(h['dock_tolerance'],.018)
        n.filter.X[6]=.03
        n.filter.X[3]=1.007
        n.i=2
        n.reset_leg()
        self.assertEqual(n.filter.X[6],0.)
        self.assertEqual(n.filter.X[3],1.007)

    def test_whole_held_out_course(self):
        d=drive(19,'trial')
        self.assertEqual(d['result'],'done')
        self.assertEqual(list(d['docks']),['A','B','C'])
        self.assertTrue(d['stationary'])
        self.assertGreater(d['minimum_gap'],0.)
        self.assertFalse(d['contact'])
        self.assertTrue(all(x<=.018 and a<=4 for x,a in d['docks'].values()))
        self.assertTrue(all(t>=30 for t in d['waits'].values()))
        self.assertIsNotNone(d['profile'])

