"""Exercise base-only transfers without starting ROS, SSH or hardware."""
import contextlib
import io
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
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
                     'maze_model/map_geometry.yaml','src/lab7_competition/package.xml'):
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
            self.assertFalse(hit)
            self.assertEqual(self.sent,[len(config),len(code),len(config)])
            root = self.rover/'.cache/lab7-oneclick'
            build = (root/cold).parents[1]
            (build/'.built').touch()
            self.assertFalse(run.sync_base(self.endpoint, code, config)[1])
            (build/'install').mkdir()
            (build/'install/setup.bash').touch()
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
            self.assertFalse(run.sync_base(('local',('~/other.bash',)),code,config)[1])
            (self.project/'src/lab7_competition/package.xml').write_bytes(b'changed')
            self.assertFalse(run.sync_base(self.endpoint,*self.bundles())[1])

    def test_prepare_still_inspects_and_never_starts(self):
        receipt = run.PREFIX+json.dumps({'kind':'INSPECTED','files':{}})
        args = ['--base-only','--race-v2','--base','pi@rover','--project',str(self.project)]
        with patch.object(run,'checked',side_effect=['LAB7_BUILT',receipt]) as send, \
                patch.object(run,'supervise') as supervise:
            self.assertEqual(run.main(args+['--prepare']),0)
            self.assertIn('__inspect base',send.call_args.args[0][-1])
            supervise.assert_not_called()
        with patch.object(run,'checked',return_value='LAB7_BUILT') as send, \
                patch.object(run,'supervise') as supervise:
            self.assertEqual(run.main(args),0)
            self.assertEqual(send.call_count,1)
            command = supervise.call_args.args[0]['base'][-1]
            self.assertIn('__agent base',command)
            self.assertIn('/settings/',command)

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
