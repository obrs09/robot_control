"""Sequential batch owner; each trial runs in a fresh isolated simulator."""
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from .config import ROOT
from .processes import atomic_json, identity, signal_owned, cleanup, tree_refs
from .report import generate
from .environment import capture


def main():
    run = Path(sys.argv[1]).resolve()
    cfg = json.loads((run/'suite.json').read_text())
    lock = (ROOT/'artifacts/.batch.lock').open('w')
    state = {'run_id':run.name,'state':'starting','started':time.time(),'headless':True,
        'owner':identity(os.getpid()),'total':len(cfg['cases'])*cfg['repeats'],'finished':0,'passed':0,'failed':0,'cancelled':0,'current':None}
    cancelled = [False]
    def stop(*_): cancelled[0]=True
    signal.signal(signal.SIGTERM,stop); signal.signal(signal.SIGINT,stop)
    try:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        state.update(state='refused',error='Another stage 6A batch is running')
        atomic_json(run/'run.json',state)
        return 2
    os.nice(5)
    state['state']='running'
    atomic_json(run/'run.json',state)
    atomic_json(ROOT/'artifacts/latest.json',{'run_id':run.name})
    process = None
    try:
        atomic_json(run/'environment.json',capture())
        generate(run,plots=False)
        for repeat in range(1,cfg['repeats']+1):
            for case in cfg['cases']:
                if cancelled[0]: break
                trial_id=f'{state["finished"]+1:03d}_{case["name"]}_r{repeat}'
                out=run/'trials'/trial_id; out.mkdir(parents=True)
                atomic_json(out/'case.json',{**case,'repeat':repeat})
                # Disjoint ROS domains and unique Gazebo transport partitions.
                # Rotate domains across trials to avoid stale DDS discovery.
                lease=None
                for offset in range(60):
                    domain=110+(state['finished']+offset)%60
                    candidate=open(f'/tmp/lighting_eval_domain_{domain}.lock','w')
                    try: fcntl.flock(candidate,fcntl.LOCK_EX|fcntl.LOCK_NB)
                    except BlockingIOError: candidate.close(); continue
                    lease=candidate; break
                if lease is None: raise RuntimeError('No isolated ROS domain is available')
                env=dict(os.environ,ROS_DOMAIN_ID=str(domain),IGN_PARTITION=f'lighting_eval_{run.name}_{trial_id}',
                    OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONNOUSERSITE='1')
                with (out/'worker.log').open('w') as log:
                    process=subprocess.Popen([sys.executable,'-s','-m','lighting_evaluation.trial','--out',str(out)],
                        env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                    state.update(current=trial_id,worker=identity(process.pid),ros_domain=domain)
                    atomic_json(run/'run.json',state)
                    print(f'START {state["finished"]+1}/{state["total"]}: {trial_id}',flush=True)
                    deadline=time.monotonic()+case['timeout']+180
                    requested_stop=False
                    while process.poll() is None:
                        if cancelled[0] or time.monotonic()>deadline:
                            if not requested_stop:
                                signal_owned(state['worker'],signal.SIGTERM)
                                requested_stop=True; stop_deadline=time.monotonic()+30
                                state['state']='stopping'
                                atomic_json(run/'run.json',state)
                            elif time.monotonic()>stop_deadline:
                                cleanup(process,tree_refs(process.pid)); break
                        time.sleep(.2)
                lease.close()
                path=out/'result.json'
                if not path.exists():
                    atomic_json(path,{'case':case,'success':False,'outcome':'cancelled' if cancelled[0] else 'failed',
                        'checks':{},'error':'Worker exited without a result','exit_code':process.poll()})
                result=json.loads(path.read_text())
                state['finished']+=1
                counter='passed' if result['success'] else ('cancelled' if result['outcome']=='cancelled' else 'failed')
                state[counter]+=1
                state.update(current=None,worker=None)
                atomic_json(run/'run.json',state)
                generate(run,plots=False)
                print(f'END {trial_id}: {result["outcome"]}',flush=True)
                process=None
            if cancelled[0]: break
        state['state']='cancelled' if cancelled[0] else ('completed' if state['failed']==0 and state['cancelled']==0 else 'completed_with_failures')
    except Exception as error:
        state.update(state='failed',error=str(error))
        if process and process.poll() is None: cleanup(process,tree_refs(process.pid))
        raise
    finally:
        state.update(ended=time.time(),current=None,worker=None)
        atomic_json(run/'run.json',state)
        generate(run,plots=True)
        lock.close()
    return 0 if state['state']=='completed' else 1


if __name__=='__main__': raise SystemExit(main())
