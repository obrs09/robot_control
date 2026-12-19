"""Regression checks for the measured maze, stop policy and replayable field runs."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
for directory in ('src/lab7_competition', 'src/lab6_pick_place'):
    sys.path.insert(0, str(ROOT / directory))
from lab7_competition.course import Course


class MeasuredFieldTests(unittest.TestCase):
    def setUp(self):
        self.course = Course(ROOT / 'my_route.yaml')

    def test_installed_snapshot_and_fixture_coordinates(self):
        packaged = ROOT / 'src/lab7_competition/config/field_route.yaml'
        self.assertEqual(yaml.safe_load(packaged.read_bytes()), yaml.safe_load(self.course.snapshot))
        self.assertEqual(self.course.order, ['a', 'b', 'c'])
        for name, expected in {'a': (-2.42, -.55), 'b': (-.45, 3.01), 'c': (.65, 1.93)}.items():
            station = self.course.stations[name]
            np.testing.assert_allclose(station['dock_pose'][:2], expected, atol=1e-8)
            np.testing.assert_allclose(station['sim_chute_outlet_xy_m'], expected)
        # Changing a drive length must not pull the physical chute along with the vehicle.
        config = yaml.safe_load(self.course.snapshot)
        entry = next(row for row in config['route'] if row.get('forward_m') == .35)
        entry['forward_m'] += .005
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'adjusted.yaml'
            path.write_text(yaml.safe_dump(config), encoding='utf-8')
            edited = Course(path).stations['a']
        self.assertAlmostEqual(abs(edited['dock_pose'][0] - edited['sim_chute_outlet_xy_m'][0]), .005)

    def test_stopping_just_past_tape_rejected(self):
        config = yaml.safe_load(self.course.snapshot)
        config['route'][-2] = {'forward_m': .03}
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'short_finish.yaml'
            path.write_text(yaml.safe_dump(config), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'clear the tape'):
                Course(path)

    def test_required_optional_and_missing_tag_runs(self):
        for folder, confirmed, skipped in (
                ('measured_field', ['3','4','6'], []), ('field_optional_missing', ['3','4'], ['6'])):
            run = ROOT / 'runs' / folder
            result = json.loads((run / 'result.json').read_bytes())
            events = json.loads((run / 'events.json').read_bytes())
            for event, wanted in [('route_tag_confirmed', confirmed), ('route_tag_skipped', skipped)]:
                self.assertEqual([e['tag'] for e in events if e['event'] == event], wanted)
            for e in events:
                if e['event'] == 'route_tag_confirmed':
                    self.assertGreater(e['capture_stamp'], e['stopped_since_stamp'])
            self.assertEqual(result['status'], 'FINISHED')
            self.assertEqual(result['staged'], dict.fromkeys(self.course.order, 4))
            self.assertEqual(result['confirmed'], dict.fromkeys(self.course.order, 4))
            self.assertEqual(len(set(result['cargo_at_end'])), 12)
            self.assertFalse(result['wall_contacts'])
            self.assertTrue(result['finish_line_crossed'])
            self.assertGreaterEqual(result['final_center_beyond_tape_m'], self.course.finish_clearance)
            for name in self.course.order:
                layers = [e['layer'] for e in events if e['event'] == 'unstacked' and e['station'] == name]
                self.assertEqual(layers, [4,3,2,1])
        run = ROOT / 'runs/field_no_tags'
        result = json.loads((run / 'result.json').read_bytes())
        self.assertEqual(result['status'], 'ABORTED')
        self.assertIn('fresh AprilTag 3', result['reason'])
        with np.load(run / 'trace.npz') as trace:
            self.assertLess(np.ptp(trace['qpos'][:, :2], axis=0).max(), .001)
