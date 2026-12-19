"""Exercise base-only transfers without starting ROS, SSH or hardware."""
import contextlib
import io
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import tarfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run_lab7 as run


class BaseCacheTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.rover = Path(temp.name)
        self.project = self.rover/'master'
        self.project.mkdir()
        for name in ('my_route.yaml','my_course.yaml','race_v2.yaml','check_course.py',
                     'maze_model/map_geometry.yaml','src/lab7_competition/package.xml',
                     'src/lab7_competition/lab7_competition/route.py'):
            (self.project/name).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT/name,self.project/name)
        self.sent = []
        self.endpoint = ('local', ())

    def bundles(self):
        args = SimpleNamespace(base_only=True, base='pi@rover')
        _, members = run.project_inputs(self.project,args,'race_v2.yaml')
        return run.make_bundle(self.project,members,split=True)

    def receiver(self, command, timeout, payload=None):
        self.assertEqual(command[2],run.RECEIVE)
        self.sent.append(len(payload))
        result = io.StringIO()
        with patch.object(Path, 'home', return_value=self.rover), patch.object(sys,'argv',command[2:]), \
                patch.object(sys,'stdin',SimpleNamespace(buffer=io.BytesIO(payload))), \
                patch.dict(sys.modules, {'fcntl':Mock()}), contextlib.redirect_stdout(result), \
                contextlib.ExitStack() as stack:
            if os.name == 'nt':
                stack.enter_context(patch.object(Path, 'symlink_to'))
            try:
                exec(run.RECEIVE,{})
            except SystemExit as error:
                if error.code != 0:
                    raise
        return result.getvalue()

    def test_cache_reuses_code_and_keeps_snapshots(self):
        code, config = self.bundles()
        with patch.object(run,'checked',side_effect=self.receiver):
            cold, hit = run.sync_base(self.endpoint, code, config)
            self.assertTrue(hit)
            self.assertEqual(self.sent,[len(config),len(code),len(config)])
            root = self.rover/'.cache/lab7-oneclick'
            build = (root/cold).parents[1]
            self.assertFalse((build/'install').exists())
            old = (root/cold/'my_route.yaml').read_bytes()
            (self.project/'my_route.yaml').write_bytes(old+b'\n# new trial\n')
            code2, config2 = self.bundles()
            self.assertEqual(code,code2)
            self.sent.clear()
            warm, hit = run.sync_base(self.endpoint,code2,config2)
            self.assertTrue(hit)
            self.assertEqual(self.sent,[len(config2)])
            self.assertNotEqual(cold,warm)
            self.assertEqual((root/cold/'my_route.yaml').read_bytes(),old)
            self.assertEqual((root/warm/'my_route.yaml').read_bytes(),old+b'\n# new trial\n')
            self.assertEqual(run.sync_base(self.endpoint,code,config),(cold,True))
            self.assertNotEqual(run.sync_base(('local',('~/other.bash',)),code,config)[0],cold)
            src='src/lab7_competition/lab7_competition/route.py'
            (self.project/src).write_bytes(b'# changed')
            code3,config3=self.bundles()
            self.assertEqual(code3,code)
            self.sent.clear()
            current,ready=run.sync_base(self.endpoint,code3,config3)
            self.assertTrue(ready)
            self.assertEqual(self.sent,[len(config3)])
            self.assertEqual((root/current/src).read_bytes(),b'# changed')
            self.assertNotEqual((root/warm/src).read_bytes(),b'# changed')
            self.assertFalse((build/'install').exists())

    def test_prepare_still_inspects_and_never_starts(self):
        receipt = run.PREFIX+json.dumps({'kind':'INSPECTED','files':{}})
        args = ['--base-only','--race-v2','--base','pi@rover','--project',str(self.project)]
        with patch.object(run,'checked',side_effect=['LAB7_PYTHON',receipt]) as send, \
                patch.object(run,'supervise') as supervise:
            self.assertEqual(run.main(args+['--prepare']),0)
            self.assertIn('__inspect base',send.call_args.args[0][-1])
            supervise.assert_not_called()
        with patch.object(run,'checked',return_value='LAB7_PYTHON') as send, \
                patch.object(run,'supervise') as supervise:
            self.assertEqual(run.main(args),0)
            self.assertEqual(send.call_count,1)
            command = supervise.call_args.args[0]['base'][-1]
            self.assertIn('__agent base',command)
            self.assertIn('/settings/',command)

    def test_real_source_snapshot_is_self_contained(self):
        _,members=run.project_inputs(ROOT, SimpleNamespace(base_only=True,base='pi@rover'),'race_v2.yaml')
        runtime,snapshot=run.make_bundle(ROOT,members,split=True,straight_profile='race_v2.yaml',west=2.70)
        with tarfile.open(fileobj=io.BytesIO(runtime)) as package:
            self.assertIn('src/create_msgs/msg/Bumper.msg',package.getnames())
            self.assertNotIn('run_lab7.py',package.getnames())
        with tarfile.open(fileobj=io.BytesIO(snapshot)) as package:
            files=package.getnames()
            self.assertIn('py_prefix/share/ament_index/resource_index/packages/lab7_competition',files)
            self.assertIn('src/lab6_pick_place/lab6_vacuum/stack.py',files)
            self.assertIn('src/lab6_pick_place/lab6_vision/files.py',files)
            for launch in ('competition','mobile_sensors'):
                self.assertIn('py_prefix/share/lab7_competition/launch/'+launch+'.launch.py',files)
            for exe in ('race','drive_mux','avoidance'):
                name='py_prefix/lib/lab7_competition/'+exe
                self.assertEqual(package.getmember(name).mode,0o755)
                source=package.extractfile(name).read()
                self.assertTrue(source.startswith(b'#!/usr/bin/python3\n'))
                compile(source,name,'exec')
                if exe=='drive_mux':
                    self.assertIn(b'tag_turn_main()',source)
            self.assertNotIn('src/lab6_pick_place/action/PickPlace.action',files)
        with patch.object(run,'checked',side_effect=self.receiver):
            path,_=run.sync_base(self.endpoint,runtime,snapshot)
        view=self.rover/'.cache/lab7-oneclick'/path
        from lab7_competition.course import Course
        course=Course(view/'race_v2.yaml',base_only=True)
        self.assertEqual(course.route.legs[0][5].value,.98)
        self.assertEqual(course.route.legs[1][5].value,2.70)
        self.assertTrue(course.mobile['straight_test'])
        self.assertAlmostEqual(course.walls[16][2],-2.952)
        self.assertAlmostEqual(course.mobile['tag_world_poses']['4'][0],-2.952)
        self.assertAlmostEqual(course.mobile['tag_world_poses']['1'][0],-2.6473)
        self.assertAlmostEqual(course.finish[0],0)
        self.assertEqual((view/'run_lab7.py').read_bytes(),(ROOT/'run_lab7.py').read_bytes())
        self.assertIn('if [[ "$scope" == base-only ]]',run.ENVIRONMENT)
        source_branch=run.ENVIRONMENT.split('if [[ "$scope" == base-only ]]')[1].split('elif [[')[0]
        self.assertNotIn('--symlink-install',source_branch)
        self.assertIn('--packages-select create_msgs',source_branch)

    def test_impossible_first_turn_rejected_before_ssh(self):
        path=self.project/'my_route.yaml'
        path.write_bytes(path.read_bytes().replace(b'forward_m: 1.25',b'forward_m: 1.20',1))
        with patch.object(run,'checked') as send, patch.object(run,'supervise') as supervise:
            with self.assertRaisesRegex(ValueError,'route step 4'):
                run.main(['--base-only','--base','pi@rover','--race-v2','--project',str(self.project)])
            send.assert_not_called()
            supervise.assert_not_called()

    def test_unrecognized_reply_does_not_start(self):
        with patch.object(run,'checked',return_value='no receipt'):
            with self.assertRaisesRegex(RuntimeError,'confirm'):
                run.sync_base(self.endpoint,*self.bundles())
