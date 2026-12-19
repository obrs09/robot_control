"""Exercise the public background lifecycle without any desktop input."""
import csv
import io
import json
from pathlib import Path
import subprocess
import sys
import time
from lighting_evaluation.config import ROOT
from lighting_evaluation.processes import alive, atomic_json


def main():
    checks={}; run=None
    def check(name,value):
        checks[name]=bool(value)
        print(name+': '+('PASS' if value else 'FAIL'),flush=True)
        if not value: raise AssertionError(name)
    def cli(command,*args):
        return subprocess.run([sys.executable,'-s','-m','lighting_evaluation.cli',command,*args],capture_output=True,text=True,timeout=20)
    def wait(predicate,timeout):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            if predicate(): return True
            time.sleep(.25)
        return bool(predicate())
    def state(): return json.loads((run/'run.json').read_text())
    def moving():
        s=state()
        if not s.get('current'): return False
        path=run/'trials'/s['current']/'samples.csv'
        if not path.exists(): return False
        rows=list(csv.DictReader(io.StringIO(path.read_text())))
        try: return bool(rows and rows[-1]['active']=='True' and abs(float(rows[-1]['linear_mps']))>.03)
        except (ValueError,TypeError): return False
    try:
        latest=ROOT/'artifacts/latest.json'
        if latest.exists():
            old=ROOT/'artifacts/runs'/json.loads(latest.read_text())['run_id']
            oldstate=json.loads((old/'run.json').read_text())
            check('no_existing_batch',oldstate['state'] not in ('running','starting','stopping') or not alive(oldstate['owner']))
        response=cli('start','--cases','clear_default','--repeats','1')
        check('start_returns',response.returncode==0)
        run=ROOT/'artifacts/runs'/json.loads(latest.read_text())['run_id']
        check('owner_survives_start_cli_exit',alive(state()['owner']))
        duplicate=cli('start','--cases','clear_default','--repeats','1')
        check('duplicate_rejected',duplicate.returncode!=0 and 'already running' in duplicate.stderr)
        check('duplicate_does_not_replace_run',json.loads(latest.read_text())['run_id']==run.name)
        response=cli('status','--json')
        check('status_reports_running',response.returncode==0 and json.loads(response.stdout)['state']=='running')
        check('actual_motion_started',wait(moving,90))
        owner=state()['owner']
        response=cli('stop','--run',run.name)
        check('stop_returns',response.returncode==0)
        check('batch_cancelled',wait(lambda:state()['state']=='cancelled',40))
        check('owner_exits',wait(lambda:not alive(owner),15))
        result=json.loads(next((run/'trials').glob('*/result.json')).read_text())
        check('trial_cancelled_and_preserved',result['outcome']=='cancelled' and not result['success'])
        check('all_owned_processes_cleaned',result.get('cleanup_survivors')==[])
        check('no_viewers',not result['metrics']['viewer_process_seen'])
        check('cancel_not_counted_as_failure',state()['failed']==0 and state()['cancelled']==1)
        check('stop_is_idempotent',cli('stop','--run',run.name).returncode==0)
        check('report_regenerates_offline',cli('report','--run',run.name).returncode==0 and (run/'summary.html').exists())
    finally:
        if run and alive(state()['owner']): cli('stop','--run',run.name)
        atomic_json(ROOT/'artifacts/control_acceptance.json',{'success':bool(checks) and all(checks.values()),
            'run_id':run.name if run else None,'checks':checks,'passed':sum(checks.values()),'failed':sum(not v for v in checks.values())})
    return 0


if __name__=='__main__': raise SystemExit(main())
