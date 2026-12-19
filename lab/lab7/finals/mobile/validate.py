"""Geometry-based closed loops. No ROS, networking or writes to the race profile."""
from pathlib import Path
import json
from simulate import drive
from replay import compare

def main():
    root=Path(__file__).resolve().parent
    rows={}
    def run(label,seed=0,case='normal',**kwargs):
        d=drive(seed,case,**kwargs)
        rows[label]=d
        print(label,d['result'],d['leg'],d['reason'],[round(x[0]*1000,1) for x in d['docks'].values()],flush=True)
        return d
    trial=run('trial',trial=True)
    assert trial['result']=='done' and trial['learned'] and trial['stationary']
    profile=json.loads(json.dumps(trial['learned']))
    run('survey',trial=True,survey=True)
    for case in ['normal','left','right','weak','conflict','blind','blocked','pinch']:
        run('race_'+case,case=case,profile=profile,repeat=True)
    for shift in [-.14,.14,.30]:
        run('tag4_'+str(shift),trial=True,survey=True,tag_shift=shift)
    for k in range(1,6):
        run('disturbance_'+str(k),k,trial=True)
    for k in [1,2,3]:
        run('stress_'+str(k),k,'stress',trial=True)
    for k in range(6,15):
        run('disturbance_'+str(k),k,trial=True)
    for k in range(4,9):
        run('stress_'+str(k),k,'stress',trial=True)
    folder=root/'reports'
    folder.mkdir(exist_ok=True)
    (folder/'closed_loop.json').write_text(json.dumps(rows,indent=2),encoding='utf8')
    replay=compare(root/'evidence'/'robot.jsonl')
    (folder/'replay.json').write_text(json.dumps(replay,indent=2),encoding='utf8')
    for label in ['trial','survey','race_normal','race_left','race_right','race_weak','tag4_-0.14','tag4_0.14']:
        d=rows[label]
        assert d['result']=='done' and d['stationary'] and not d['contact'] and d['min_gap']>0,label
    assert rows['race_left']['first_bypass']['w']<0
    assert rows['race_right']['first_bypass']['w']>0
    for label in ['race_conflict','race_blind','race_blocked','race_pinch','tag4_0.3']:
        d=rows[label]
        assert d['result']=='fault' and d['stationary'] and not d['contact'],label
    misses=[k for k,d in rows.items() if k.startswith(('disturbance','stress')) and (d['result']!='done' or not d['stationary'] or d['contact'] or d['min_gap']<=0)]
    print('Nominal and safety checks passed. Unresolved disturbance cases:',misses)
    return int(bool(misses))

if __name__=='__main__':
    raise SystemExit(main())
