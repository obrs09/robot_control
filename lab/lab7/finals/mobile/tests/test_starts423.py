"""No ROS or network. Verify the actual controller flags and station-test replay."""
import io,json,sys,subprocess,tarfile,tempfile,shutil,unittest
from pathlib import Path
from unittest.mock import patch
from contextlib import redirect_stdout,redirect_stderr
from math import pi
import run,station
from field import ROOT,setup,wrap
from navigation import Navigator
from replay import compare
from panels import load
from straight import load_start
from survey import configure,build


class Starts(unittest.TestCase):
    def test_station_layout(self):
        for key,leg,heading,length,tag in [('A',5,0,.70,'1'),('B',10,pi,.70,'5'),('C',13,0,.73,'5')]:
            f,h,r=setup()
            n=Navigator(f,h,r,from_station=key,trial=True,panels=load())
            self.assertEqual(n.pose,(*r['legs'][leg-2]['to'],heading))
            self.assertEqual(n.pose[:2],n.filter.pose()[:2])
            self.assertAlmostEqual(wrap(n.yaw-n.filter.pose()[2]),0.)
            self.assertEqual((n.i+1,n.state,n.station_start['exit_tag']),(leg,'turn',tag))
            self.assertAlmostEqual(n.errors()[0],length)
            self.assertEqual((n.filter.count,n.used,n.visual_lock,n.straight,n.tail.anchor),(0,0,False,False,None))
            self.assertEqual(r['start'],[0,0,90])
            self.assertLess(n.tick(0.,[0.]*5,h['ir_baseline'])[1],0)
            self.assertEqual(n.tick(.05,[0.]*5,h['ir_baseline'],contact=True),(0.,0.))
            self.assertEqual(n.state,'fault')

    def test_no_connection_for_local_or_invalid_options(self):
        with patch.object(subprocess,'run') as ssh,patch.object(subprocess,'Popen') as worker:
            with patch.object(sys,'argv',['run.py','--local','--from','a','--back-cm','8']),redirect_stdout(io.StringIO()) as out:
                self.assertEqual(run.main(),0)
                self.assertIn('0.620 m back',out.getvalue())
                self.assertNotIn('Tag 4',out.getvalue())
            for bad in ['--from A --probe','--from A --ready','--from D','--from B --back-cm nan',
                        '--from A --back-cm -1','--from A --back-cm 31','--back-cm 8','--from C --check']:
                with patch.object(sys,'argv',['run.py']+bad.split()),redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
                    run.main()
            ssh.assert_not_called()
            worker.assert_not_called()

    def test_replay_placement(self):
        f,h,r=setup()
        prior=load_start(ROOT/'config')
        configure(h,r,prior)
        n=Navigator(f,h,r,trial=True,panels=load(),straight=prior,from_station='A',back_cm=8.)
        self.assertAlmostEqual(n.x,-2.15)
        rows=[dict(event='start',mode='survey',station_start=n.station_start,pose=n.pose)]
        for k in range(4):
            cmd=n.tick(k*.05,[0.]*5,h['ir_baseline'])
            rows.append(dict(event='sample',state=n.state,cmd=cmd,leg=n.i+1,odom=[0.]*5,
                             flags=[False]*6,control_s=k*.05,ir_stamp=k*.05,ir=h['ir_baseline'],pose=n.pose))
        rows.extend([dict(event='end',success=True,reason='',station_start=n.station_start,pose=n.pose),dict(event='zero',stationary=True)])
        with tempfile.TemporaryDirectory() as tmp:
            shutil.copytree(ROOT/'config',Path(tmp)/'config')
            log=Path(tmp)/'robot.jsonl'
            log.write_text('\n'.join(map(json.dumps,rows)))
            self.assertIsNone(compare(log)['first_difference'])
            self.assertFalse(build(log)['full_course'])

    def test_mock_ssh_go_and_depart_do_not_save_trial(self):
        popen=subprocess.Popen
        commands=[]
        def transfer(cmd,**kw):
            if 'input' in kw:
                with tarfile.open(fileobj=io.BytesIO(kw['input'])) as t:
                    self.assertIn(b'"${@:2}"',t.extractfile('bootstrap.sh').read())
                return subprocess.CompletedProcess(cmd,0)
            self.assertNotIn('trial.json',cmd[-1])
            buf=io.BytesIO()
            with tarfile.open(fileobj=buf,mode='w:gz') as t:
                for name in ['route.json','hardware.json','field.json']:
                    t.add(ROOT/'config'/name,arcname='config/'+name)
                data=b'{"event":"zero","stationary":true}\n'
                obj=tarfile.TarInfo('robot.jsonl')
                obj.size=len(data)
                t.addfile(obj,io.BytesIO(data))
            return subprocess.CompletedProcess(cmd,0,stdout=buf.getvalue())
        def worker(cmd,**kwargs):
            commands.append(cmd[-1])
            script="""import sys
for prompt,reply in [('MOBILE_WAIT_FOR_GO','go'),('MOBILE_STATION C-123','depart C-123')]:
 print(prompt,flush=True)
 for _ in range(20):
  line=sys.stdin.readline().strip()
  if line!='live':break
 assert line==reply
"""
            return popen([sys.executable,'-c',script],**kwargs)
        with tempfile.TemporaryDirectory() as tmp,patch.object(run,'ROOT',Path(tmp)), \
                patch.object(subprocess,'run',transfer),patch.object(subprocess,'Popen',worker), \
                patch.object(sys.stdin,'isatty',return_value=True),patch.object(run,'wait_for_enter',return_value=True) as enter:
            for name in run.FILES:
                p=ROOT/name
                if p.is_dir():shutil.copytree(p,Path(tmp)/name)
                else:shutil.copyfile(p,Path(tmp)/name)
            for args in [[],['--trial']]:
                with patch.object(sys,'argv',['run.py','--from','B']+args),redirect_stdout(io.StringIO()):
                    self.assertEqual(run.main(),0)
                self.assertFalse((Path(tmp)/'learned/race_profile.json').exists())
            self.assertTrue(commands[0].endswith(' survey B 0.0'))
            self.assertTrue(commands[1].endswith(' trial B 0.0'))
            self.assertEqual(enter.call_count,4)
            self.assertEqual(enter.call_args_list[0].kwargs,{'placement':'B'})
            self.assertEqual(enter.call_args_list[1].args,('C',))

