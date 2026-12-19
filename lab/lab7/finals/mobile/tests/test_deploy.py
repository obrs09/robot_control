"""Exercise both SSH phases and log retrieval with a local stand-in, no network."""
import io
import json
from types import SimpleNamespace
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import unittest
from unittest.mock import patch

import run
from learned import learn,load,save
from navigation import Navigator
from robot import Lease


def profile(key):
    return learn(SimpleNamespace(state='done',h=run.setup()[1],straight_fix={'method':'visual','verified':True},
                 ratios=[.5,.7,.9,1.,1.1,1.3],turn_scale=1.01,scale_samples=[1.,1.02]),key)

class Deployment(unittest.TestCase):
    def test_live_lease_and_retrieval(self):
        payload=run.bundle()
        calls=[]
        proc=subprocess.Popen
        def transfer(cmd,**kwargs):
            calls.append(cmd)
            if 'input' in kwargs:
                with tarfile.open(fileobj=io.BytesIO(kwargs['input'])) as t:
                    self.assertIn('bootstrap.sh',t.getnames())
                return subprocess.CompletedProcess(cmd,0)
            buf=io.BytesIO()
            with tarfile.open(fileobj=buf,mode='w:gz') as t:
                for name,data in [('robot.jsonl',b'{"event":"zero","stationary":true}\n'),
                                  ('sensors.log',b'test'),('../escape',b'no')]:
                    info=tarfile.TarInfo(name)
                    info.size=len(data)
                    t.addfile(info,io.BytesIO(data))
            return subprocess.CompletedProcess(cmd,0,stdout=buf.getvalue())
        def launch(cmd,**kwargs):
            calls.append(cmd)
            return proc([sys.executable,'-c',
                         "import sys; assert sys.stdin.readline().strip()=='live'; print('mock worker')"],
                        **kwargs)
        with tempfile.TemporaryDirectory() as tmp, patch.object(run,'ROOT',Path(tmp)), \
                patch.object(run,'bundle',return_value=payload),patch.object(sys,'argv',['run.py','--check']), \
                patch.object(subprocess,'run',transfer),patch.object(subprocess,'Popen',launch):
            self.assertEqual(run.main(),0)
            log=next(Path(tmp).glob('runs/*/robot.jsonl'))
            self.assertIn('stationary',log.read_text())
            self.assertTrue(log.with_suffix('.summary.json').exists())
            self.assertFalse((log.parent.parent/'escape').exists())
            self.assertEqual(len(calls),3)
            self.assertTrue(all(c[0]=='ssh' for c in calls))
            self.assertIn('bootstrap.sh /home/pi/.lab5_bot_maze.env check',calls[1][-1])

    def test_trial_ready_race_and_failed_replacement(self):
        uploads=[]
        proc=subprocess.Popen
        statuses=[]
        def ssh(cmd,**kw):
            if 'input' in kw:
                with tarfile.open(fileobj=io.BytesIO(kw['input'])) as tar:
                    uploads.append(json.load(tar.extractfile('race_profile.json'))
                                   if 'race_profile.json' in tar.getnames() else None)
                return subprocess.CompletedProcess(cmd,0)
            buf=io.BytesIO()
            with tarfile.open(fileobj=buf,mode='w:gz') as tar:
                if cmd[-1].endswith(' trial.json'):
                    key=cmd[-1].split(' &&')[0].split('/')[-1]
                    data=json.dumps(profile(key if len(uploads)==1 else 'another-run')).encode()
                    item=tarfile.TarInfo('trial.json')
                    item.size=len(data)
                    tar.addfile(item,io.BytesIO(data))
            return subprocess.CompletedProcess(cmd,0,stdout=buf.getvalue())
        def worker(cmd,**kw):
            mode=cmd[-1].split()[-1]
            statuses.append(mode)
            script="import sys\nassert sys.stdin.readline()=='live\\n'\n"
            if mode=='ready':
                script+="print('MOBILE_WAIT_FOR_GO',flush=True)\n"
                script+="for _ in range(20):\n line=sys.stdin.readline()\n if line!='live\\n': break\n"
                script+="assert line=='go\\n' and sys.stdin.readline()=='live\\n'\n"
            if mode=='ready':
                script+="for key in ('A-11111','B-22222','C-33333'):\n print('MOBILE_STATION '+key,flush=True)\n for _ in range(20):\n  line=sys.stdin.readline()\n  if line!='live\\n':break\n assert line=='depart '+key+'\\n' and sys.stdin.readline()=='live\\n'\n"
            return proc([sys.executable,'-c',script],**kw)
        with tempfile.TemporaryDirectory() as tmp, patch.object(run,'ROOT',Path(tmp)), \
                patch.object(subprocess,'run',ssh),patch.object(subprocess,'Popen',worker), \
                patch.object(sys.stdin,'isatty',return_value=True), \
                patch.object(run,'wait_for_enter',return_value=True) as enter:
            for name in run.FILES:
                (Path(tmp)/name).write_text('mock')
            active=Path(tmp)/'learned/race_profile.json'
            for flag,result in [('--trial',0),('--ready',0),('',0),('--trial',2)]:
                with patch.object(sys,'argv',['run.py']+([flag] if flag else [])):
                    self.assertEqual(run.main(),result)
                if len(uploads)==1:
                    saved=active.read_bytes()
                self.assertEqual(saved,active.read_bytes())
            self.assertEqual([c.args for c in enter.call_args_list],[(),('A',),('B',),('C',)])
            self.assertEqual(statuses,['trial','ready','race','trial'])
            self.assertEqual(uploads,[None,json.loads(saved),json.loads(saved),None])
            self.assertEqual(len(list(Path(tmp).glob('runs/*/race_profile.json'))),2)

    def test_calibration_required_before_ssh(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(run,'ROOT',Path(tmp)), \
                patch.object(subprocess,'run') as ssh,patch.object(sys,'argv',['run.py']):
            path=Path(tmp)/'learned/race_profile.json'
            with self.assertRaises(SystemExit):
                run.main()
            h=run.setup()[1]
            record=profile('trial')
            save(path,record,h)
            with self.assertRaises(ValueError):
                load(path,dict(h,host='different'))
            path.write_text(json.dumps(dict(record,turn_scale=1.02)))
            with self.assertRaises(SystemExit):
                run.main()
            ssh.assert_not_called()

    def test_go_only_when_armed(self):
        for enabled in (False,True):
            sent=[]
            lease=Lease(run.setup()[1],sent.append)
            if enabled:
                lease.armed.set()
            with patch('robot.os.read',side_effect=[b'live\ng',b'o\n',b'']):
                lease.read_master()
            self.assertEqual(lease.go.is_set(),enabled)
            self.assertTrue(lease.reason)
            self.assertEqual(sent[-1],(0.,0.))

    def test_incomplete_practice_cannot_save(self):
        nav=SimpleNamespace(state='done',straight_fix=True,scale_samples=[1.])
        with self.assertRaises(ValueError):
            learn(nav,'incomplete')
        nav.state='fault'
        nav.scale_samples.append(1.)
        with self.assertRaises(ValueError):
            learn(nav,'fault')

    def test_fresh_pose_and_direct_start(self):
        record=profile('run1')
        f,h,r=run.setup()
        nav=Navigator(f,h,r,profile=record)
        self.assertEqual(nav.pose[:2],tuple(r['start'][:2]))
        self.assertAlmostEqual(nav.distance_scale,1.01)
        self.assertNotIn('ratios',record)
        self.assertGreater(nav.tick(0,[0]*5,[6,3,4,0,3,4])[0],0)
        nav.travel=.23
        nav.tick(.05,[0]*5,[6,3,4,0,3,4])
        self.assertEqual(nav.state,'drive')
        self.assertFalse(nav.straight)
        with self.assertRaises(ValueError):
            Navigator(f,h,r,profile=record,trial=True)
