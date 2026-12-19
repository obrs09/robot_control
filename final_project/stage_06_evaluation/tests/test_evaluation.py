import json
import math
from pathlib import Path
import tempfile
import os
import subprocess
import sys
import io
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from lighting_evaluation.config import load_suite
from lighting_evaluation.metrics import stats, box_gap, summarize
from lighting_evaluation.processes import alive, identity, signal_owned, atomic_json
from lighting_evaluation.report import generate


class EvaluationTests(unittest.TestCase):
    def test_injection_event_preserves_scenario_kind(self):
        from lighting_evaluation.recorder import Recorder
        file=io.StringIO()
        fake=SimpleNamespace(events=[],event_file=file,get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=2_000_000_000)))
        event=Recorder.event(fake,'injection',kind='dynamic')
        self.assertEqual(event['type'],'injection')
        self.assertEqual(event['kind'],'dynamic')
        self.assertEqual(json.loads(file.getvalue())['sim'],2.)

    def test_suite_keeps_front_sector(self):
        suite=load_suite()
        self.assertEqual(suite['repeats'],3)
        self.assertEqual(len(suite['cases']),12)
        self.assertTrue(all(abs(math.degrees(math.atan2(-1.4,3.))+c['direction']*c['angle'])<=40 for c in suite['cases']))

    def test_select_cases_and_repeat(self):
        s=load_suite(cases='tag_loss,clear_default',repeats=2)
        self.assertEqual([c['name'] for c in s['cases']],['clear_default','tag_loss'])
        self.assertEqual(s['repeats'],2)

    def test_unknown_case_rejected(self):
        with self.assertRaises(ValueError): load_suite(cases='typo')

    def test_zero_repeat_rejected(self):
        with self.assertRaises(ValueError): load_suite(repeats=0)

    def test_missing_and_nan_do_not_become_perfect_accuracy(self):
        s=stats([None,float('nan'),float('inf')])
        self.assertEqual(s['count'],0)
        self.assertIsNone(s['mean'])
        self.assertIsNone(s['max'])

    def test_statistics(self):
        s=stats([1,2,3,4])
        self.assertEqual(s['mean'],2.5)
        self.assertAlmostEqual(s['rms'],math.sqrt(7.5))
        self.assertAlmostEqual(s['p95'],3.85)

    def test_clearance_uses_robot_and_obstacle_boundary(self):
        obstacles=[{'x':1.,'y':0.,'sx':.3,'sy':.3}]
        self.assertAlmostEqual(box_gap(0,0,obstacles),.51)
        self.assertLess(box_gap(1,0,obstacles),0)
        self.assertIsNone(box_gap(0,0,[]))

    def test_diagonal_clearance_and_nearest_obstacle(self):
        obstacles=[{'x':1.,'y':1.,'sx':.4,'sy':.4},{'x':5.,'y':5.,'sx':.4,'sy':.4}]
        self.assertAlmostEqual(box_gap(0,0,obstacles),math.hypot(.8,.8)-.34)

    def test_measurement_coverage_counts_missing_rows(self):
        row={'phase':'navigation','arc_started':False,'x':0.,'y':0.,'radius_m':3.,'front_deg':0.,
            'wall':1.,'sim':1.,'beam_deg':2.,'target_visible':True,'gap_m':.4,'scan_count':1,'image_count':1}
        rows=[row,{**row,'x':.3,'y':.4,'wall':2.,'sim':1.5,'beam_deg':None,'target_visible':False}]
        m=summarize(rows,[],{'radius':2.},[])
        self.assertEqual(m['beam_coverage'],.5)
        self.assertEqual(m['target_visible_ratio'],.5)
        self.assertEqual(m['path_length_m'],.5)
        self.assertEqual(m['real_time_factor'],.5)
        self.assertIsNone(m['arc_radius_deviation_m']['mean'])

    def test_old_pid_identity_never_signalled(self):
        with patch('lighting_evaluation.processes.alive',return_value=False), patch('os.kill') as kill:
            signal_owned({'pid':99999,'created':1.},15)
            kill.assert_not_called()

    def test_identity_matches_across_python_processes(self):
        ref=identity(os.getpid())
        code='import json; from lighting_evaluation.processes import identity; print(json.dumps(identity('+str(os.getpid())+')))'
        other=json.loads(subprocess.check_output([sys.executable,'-s','-c',code],text=True))
        self.assertEqual(ref,other)
        self.assertTrue(alive(other))
        self.assertFalse(alive({**ref,'start_ticks':ref['start_ticks']+1}))

    def test_json_rejects_nonfinite_metrics(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError): atomic_json(Path(d)/'x.json',{'value':float('nan')})

    def test_expected_stop_and_failure_are_separate(self):
        with tempfile.TemporaryDirectory() as d:
            run=Path(d)
            atomic_json(run/'run.json',{'state':'completed_with_failures','total':3})
            case=load_suite(cases='blocked_sector')['cases'][0]
            for i,(outcome,success) in enumerate([('expected_stop',True),('failed',False),('cancelled',False)]):
                folder=run/'trials'/str(i); folder.mkdir(parents=True)
                atomic_json(folder/'result.json',{'case':case,'success':success,'outcome':outcome})
            generate(run,plots=False)
            result=json.loads((run/'summary.json').read_text())
            self.assertEqual((result['passed'],result['failed'],result['cancelled']),(1,1,1))
            self.assertEqual(result['groups']['blocked_sector']['reached_goal'],0)
            self.assertEqual(result['groups']['blocked_sector']['expected_stop'],1)
            self.assertTrue((run/'summary.html').exists())


if __name__=='__main__': unittest.main()
