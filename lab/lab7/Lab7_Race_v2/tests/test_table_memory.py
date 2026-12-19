"""Offline tests for the camera-only command and the next cold start."""
import io
import json
import runpy
from types import SimpleNamespace
from pathlib import Path
import sys
import tarfile
import tempfile
import unittest
from unittest.mock import MagicMock, patch

import numpy as np
import cv2

ROOT = Path(__file__).resolve().parents[1]
for directory in ('', 'src/lab7_competition', 'src/lab6_pick_place'):
    sys.path.insert(0, str(ROOT / directory))

import run_lab7 as run
from lab7_competition.course import Course
from lab7_competition.lab5_math import matrix_from_pose
from lab7_competition.table_memory import StablePair, binding, saved_pair
from lab7_competition.stereo import table_matches


class TableMemoryTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.path = self.root / run.TABLE_MEMORY
        self.st = dict(Course(ROOT/'my_route.yaml').stations['a'],
                       left_tag_params='course', right_tag_params='course')
        self.files = {s: self.root/(s+'.yaml') for s in ('left', 'right')}
        for side, path in self.files.items():
            path.write_text(side)
        self.ref = binding('a', self.st, self.files, self.root, self.root)
        self.H = [np.diag([1., -1., -1., 1.]) for _ in range(2)]
        for i, h in enumerate(self.H):
            h[:3, 3] = [-.15-.09*i, 0, .52]
        self.obs = [h @ matrix_from_pose(self.ref['base_from_tag']) for h in self.H]

    def record(self):
        stream = StablePair(self.ref, 0)
        for n in range(1, 9):
            t = n * 50_000_000
            item = stream.push([t,t+1000], self.obs, t+2000)
            if n < 8:
                self.assertIsNone(item)
        return item

    def save(self, item):
        self.path.parent.mkdir(exist_ok=True)
        self.path.write_text(json.dumps({'a': item}))

    def load(self, **opts):
        return saved_pair('a', dict(self.st, **opts), self.files, self.root, self.root)

    def test_cold_restart_live_fallback_and_forced_modes(self):
        self.assertIsNone(self.load())
        with self.assertRaisesRegex(ValueError, 'record-tags'):
            self.load(table_tag_mode='saved')
        self.save(self.record())
        np.testing.assert_allclose(self.load(), self.H, atol=1.e-10)
        self.assertIsNone(self.load(table_tag_mode='live'))
        for key, value in [('tag_id', 8), ('base_from_tag_xyz_m', [0,0,0]), ('left_device', '/dev/video6')]:
            with self.assertRaisesRegex(ValueError, 'record-tags'):
                self.load(**{key:value})
        self.files['left'].write_text('changed calibration')
        with self.assertRaisesRegex(ValueError, 'record-tags'):
            self.load()

    def test_bad_geometry_or_wrong_station_never_falls_back(self):
        item = self.record()
        item['camera_from_base']['left'][0][0] = -1.
        self.save(item)
        with self.assertRaisesRegex(ValueError, 'rigid'):
            self.load()
        item = self.record()
        item['binding']['station'] = 'b'
        self.save(item)
        with self.assertRaisesRegex(ValueError, 'changed'):
            self.load()
        self.path.write_text('{bad')
        with self.assertRaisesRegex(ValueError, 'record-tags'):
            self.load()

    def test_saved_extrinsics_reconstruct_four_fresh_cubes_without_tag_pixels(self):
        self.save(self.record())
        K = np.array([[850., 0, 640], [0, 850., 360], [0, 0, 1.]])
        cameras = [(K, np.zeros(5), np.eye(3), np.c_[K, np.zeros(3)], h) for h in self.load()]
        targets = np.array(self.st['slots_m'])
        for shift in (0., .012):
            points = targets + [shift, 0., 0.]
            images = []
            for *_, h in cameras:
                frame = np.full((720,1280,3), 230, dtype=np.uint8)
                for p in points:
                    uvz = K @ (h[:3,:3] @ p + h[:3,3])
                    cv2.circle(frame, tuple(np.rint(uvz[:2]/uvz[2]).astype(int)), 16, (20,)*3, -1)
                images.append(frame)
            matches = table_matches(*images, cameras, self.st)
            self.assertEqual(len(matches), 4)
            np.testing.assert_allclose([m[0][:2] for m in matches], points[np.argsort(points[:,0]),:2], atol=.001)
        self.assertFalse(table_matches(images[0], np.full_like(images[1], 230), cameras, self.st))

    def test_stale_skew_repeated_and_unstable_observations(self):
        stream = StablePair(self.ref, 0)
        for n in range(1, 16):
            t = n*50_000_000
            self.assertIsNone(stream.push([t,t], self.obs, t+600_000_000))
            self.assertIsNone(stream.push([t,t+150_000_000], self.obs, t+150_000_000))
        self.assertFalse(stream.window)
        for n in range(1, 16):
            t = n*50_000_000
            self.assertIsNone(stream.push([t,50_000_000], self.obs, t))
        self.assertEqual(len(stream.window), 1)
        for n in range(2, 14):
            t = n*50_000_000
            noisy = np.array(self.obs)
            noisy[0, 0, 3] += .03 * (n % 2)
            self.assertIsNone(stream.push([t,t], noisy, t))
        self.assertIn('unstable', stream.reason)

    def test_camera_only_plan_no_base_or_other_logins(self):
        with patch('run_lab7.signal.signal'), patch('run_lab7.checked') as ssh, patch('sys.stderr',new_callable=io.StringIO) as out:
            self.assertEqual(run.main(['--plan','--record-tags','a','--a','user@host-a']), 0)
            self.assertIn('a: user@host-a', out.getvalue())
            self.assertNotIn('base:', out.getvalue())
            ssh.assert_not_called()
            with self.assertRaises(SystemExit):
                run.main(['--base-only','--record-tags'])
        for mode, role in [('__agent', 'a'), ('__inspect', 'base')]:
            with self.assertRaisesRegex(ValueError, 'Invalid worker'):
                run.main([mode, role, '1'*32, 'my_route.yaml', 'record-tags'])

    def test_launch_only_starts_cameras_and_detectors_when_recording(self):
        modules = {key: MagicMock() for key in (
            'ament_index_python.packages', 'launch', 'launch.actions', 'launch.launch_description_sources',
            'launch.substitutions', 'launch_ros.actions', 'launch_ros.parameter_descriptions')}
        modules['ament_index_python.packages'].get_package_share_directory.return_value = str(ROOT/'src/lab7_competition')
        modules['launch.substitutions'].LaunchConfiguration.side_effect = lambda k: SimpleNamespace(perform=lambda ctx:ctx[k])
        modules['launch_ros.actions'].Node.side_effect = lambda **kw:kw['executable']
        modules['launch.actions'].GroupAction.side_effect = lambda nodes:nodes[1:]
        ctx = dict(config=str(ROOT/'my_route.yaml'), role='station', station='a', base_only='false',
                   record_tags='true', enable_motion='false', start_driver='true', start_fk='true')
        with patch.dict(sys.modules, modules):
            launch = runpy.run_path(str(ROOT/'src/lab7_competition/launch/competition.launch.py'))
            setup = launch['setup']
            with patch.dict(setup.__globals__, {'stereo_files':lambda *a,**kw:self.files if a[1]=='yaml' else dict(left=None,right=None)}):
                self.assertEqual(setup(ctx), [['v4l2_camera_node','rectify_node','apriltag_node'] * 2])
                with self.assertRaisesRegex(ValueError, 'camera-only'):
                    setup(dict(ctx, enable_motion='true'))
                with patch('lab7_competition.table_memory.saved_pair', return_value=self.H):
                    collection = setup(dict(ctx, record_tags='false', start_driver='false', start_fk='false', start_cameras='true'))
                    self.assertEqual(collection, [['pick_place_server','v4l2_camera_node','v4l2_camera_node','table_vision']])

    def test_master_commits_only_complete_request_and_redistributes(self):
        item = self.record()
        self.save(item)
        old = self.path.read_bytes()
        report = run.PREFIX + json.dumps({'kind':'INSPECTED','files':{},'record':item})
        with patch('run_lab7.checked', return_value=report), self.assertRaisesRegex(RuntimeError, 'No table records changed'):
            run.prepare({'a':('host-a',()), 'b':('host-b',())}, b'x', 'a'*32, 10, self.root, record_path=self.path)
        self.assertEqual(self.path.read_bytes(), old)
        self.path.write_text(json.dumps({'b':{'preserve':True}}))
        with patch('run_lab7.checked', return_value=report) as calls:
            run.prepare({'a':('host-a',())}, b'x', 'a'*32, 10, self.root, record_path=self.path)
            self.assertIn('record-tags', calls.call_args.args[0][-1])
        self.assertTrue(json.loads(self.path.read_bytes())['b']['preserve'])
        np.testing.assert_allclose(self.load(), self.H, atol=1.e-10)
        for file in ['my_route.yaml','my_course.yaml','race_profile.yaml','race_v2.yaml','check_course.py','maze_model/map_geometry.yaml']:
            (self.root/file).parent.mkdir(parents=True, exist_ok=True)
            (self.root/file).write_bytes((ROOT/file).read_bytes())
        args = run.argparse.Namespace(a='station-a', b='station-b', c='station-c', base='rover')
        for profile in ('my_route.yaml','race_profile.yaml','race_v2.yaml'):
            _, members = run.project_inputs(self.root, args, profile)
            with tarfile.open(fileobj=io.BytesIO(run.make_bundle(self.root,members))) as bundle:
                self.assertEqual(bundle.extractfile(run.TABLE_MEMORY.as_posix()).read(), self.path.read_bytes())
        args.base_only = True
        self.assertNotIn(self.path, run.project_inputs(self.root,args)[1])
        args.base_only = False
        args.record_tags = 'all'
        endpoints, members = run.project_inputs(self.root,args)
        self.assertEqual(set(endpoints), set('abc'))
        self.assertNotIn(self.path, members)


if __name__ == '__main__':
    unittest.main()

