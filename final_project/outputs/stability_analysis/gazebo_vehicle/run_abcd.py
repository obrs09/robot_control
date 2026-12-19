"""Run nine new Gazebo experiments plus two checks; retain the existing D data."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor, as_completed
import subprocess, sys, os, json, time, hashlib

HERE=Path(__file__).resolve().parent
OUT=HERE/'abcd'
OUT.mkdir(exist_ok=True)
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def experiment(case,scenario,dt=.0002,segments=6,suffix=''):
    name=f'{case}_{scenario}{suffix}'
    world=OUT/(name+'.sdf')
    args=[sys.executable,'-s',str(HERE/'make_world.py'),'--case',case,
          '--name',name,'--output-dir',str(OUT),'--dt',str(dt),'--segments',str(segments)]
    if scenario=='bump':args.append('--bump')
    subprocess.run(args,check=True,stdout=subprocess.DEVNULL)
    csv=OUT/(name+'.csv');log=OUT/(name+'.log')
    command=[str(HERE/'build/vehicle_runner'),str(world),str(csv),
             'turn' if scenario=='turn' else 'straight','.25',str(dt),'31']
    env=dict(os.environ,IGN_PARTITION=f'vehicle_abcd_{os.getpid()}_{name}')
    start=time.monotonic()
    print('START '+name,flush=True)
    with log.open('w') as stream:
        subprocess.run(command,env=env,stdout=stream,stderr=subprocess.STDOUT,check=True,timeout=900)
    assert f'Finished {round(31/dt)} physics iterations' in log.read_text()
    print(f'DONE {name} ({time.monotonic()-start:.1f} s)',flush=True)
    return dict(case=case,scenario=scenario,name=name,dt_s=dt,segments=segments,
                model=str(world.relative_to(HERE)),trajectory=str(csv.relative_to(HERE)),
                model_sha256=sha(world),trajectory_sha256=sha(csv),new_run=True,
                validation=bool(suffix))

def main():
    jobs=[(case,scenario) for scenario in ('straight','turn','bump') for case in 'ABC']
    jobs.extend([('A','bump',.0001,6,'_dt_half'),('A','bump',.0002,12,'_12seg')])
    results=[]
    with ThreadPoolExecutor(max_workers=3) as pool:
        futures=[pool.submit(experiment,*job) for job in jobs]
        for future in as_completed(futures):results.append(future.result())
    for scenario in ('straight','turn','bump'):
        csv=HERE/(scenario+'.csv');world=HERE/('D_bump.sdf' if scenario=='bump' else 'D_flat.sdf')
        assert 'Finished 155000 physics iterations' in (HERE/(scenario+'.log')).read_text()
        results.append(dict(case='D',scenario=scenario,name=scenario,dt_s=.0002,segments=6,
                            model=world.name,trajectory=csv.name,model_sha256=sha(world),
                            trajectory_sha256=sha(csv),new_run=False,validation=False))
    manifest=dict(runner_sha256=sha(HERE/'build/vehicle_runner'),runs=results)
    (OUT/'run_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    print('COMPLETE: 9 new scenarios, 2 new convergence checks, 3 retained D scenarios',flush=True)

if __name__=='__main__':main()
