"""Replay both B return deadlocks, then feed simulated sensors after divergence."""
from copy import deepcopy
import gzip
import json
from math import dist, degrees
from pathlib import Path
from decisions424 import sample
from field import ROOT, setup, crossed, wrap
from navigation import Navigator
from panels import load
from straight import load_start
from survey import configure
from empirical import Plant, DT
from station import prompt, retrace

RUNS=sorted((ROOT/'evidence/return434').iterdir())

def recorded(path,*,override=None):
    cfg=path/'config'
    f,h,r=setup(cfg)
    prior=load_start(cfg)
    if override:h['speeds']=override.copy()
    configure(h,r,prior)
    n=Navigator(f,h,r,straight=prior,trial=True,panels=load(cfg))
    with gzip.open(path/'robot.jsonl.gz','rb') as fh:
        samples=[q for q in map(json.loads,fh) if q['event']=='sample']
    cmd=None
    for i,q in enumerate(samples):
        cmd=sample(n,q,cmd)
        if q['state']!=n.state or dist(cmd,q['cmd'])>1e-7:
            assert q['leg']==10 and q['state']=='replan' and n.state=='drive' and cmd[0]>0,(i+1,n.state,n.reason,cmd,q['cmd'])
            assert not any(any(s['cmd']) for s in samples[i:])
            return n,cmd,samples[max(0,i-30):i+1],dict(run=path.name,sample=i+1,
                zero_ticks=len(samples)-i,old_cmd=q['cmd'],new_cmd=cmd,proof=retrace(n)[1])
        n.events.clear()
    raise AssertionError('same deadlock')

def branch(seed,k,omit=None):
    n=deepcopy(seed[0])
    cmd,ss,meta=seed[1:]
    q=ss[-1]
    b=Plant(k,n.field,n.h,n.route,omit)
    b.x,b.y,b.yaw=n.pose
    b.gap=n.field.clear(b.x,b.y)-n.h['radius']
    b.odo=list(q['odom'][:3])
    b.sensor=list(q['odom'])
    b.v,b.w=q['odom'][3:]
    b.ir,b.flags,b.ir_stamp=q['ir'],q['flags'],0.
    for w in ss[-len(b.kernels[0])-1:-1]:b.inputs.appendleft(w['cmd'])
    stamp=q['odom_stamp_ns']
    t0=q['control_s']
    track=[];dock=None
    for j in range(1,5001):
        t=t0+j*DT
        b.advance(cmd)
        o,raw,bits,tag=b.sense(j,n.wanted_tag())
        if j%b.tape['length'] in b.odom_ticks:stamp=q['odom_stamp_ns']+round(j*DT*1e9)
        state=n.state
        if prompt(n) and t-n.enter>=n.route['dwell_s'][n.leg['dock']]:n.departure=prompt(n)
        cmd=n.tick(t,o,raw,bits,b.hit,tag,ir_stamp=t0+b.ir_stamp,
                   odom_stamp_ns=stamp,odom_frames=q['odom_frames'],previous_cmd=cmd)
        if state!=n.state:
            track.append((round(t-t0,3),n.i+1,n.state,n.reason,round(n.errors()[0],4)))
            if n.state=='dwell' and n.leg.get('dock')=='C':
                dock=[dist((b.x,b.y),n.leg['to']),abs(degrees(wrap(b.yaw-n.angle)))]
        n.events.clear()
        if b.hit or n.state in ('fault','done') or n.state=='replan' and t-n.enter>9:break
    for j in range(len(b.kernels[0])+3):b.advance((0.,0.))
    done=bool(n.state=='done' and not b.hit and b.gap>0 and crossed(n.field,n.h,b.x,b.y)
        and abs(b.v)<.012 and abs(b.w)<.055 and dock and dock[0]<=.018 and dock[1]<=4)
    return dict(run=meta['run'],index=k,omit=omit,done=done,leg=n.i+1,state=n.state,reason=n.reason,contact=b.hit,
                min_gap_m=b.gap,dock=dock,truth=[b.x,b.y,b.yaw],estimate=n.pose,trace=track,
                last_decision=n.decision if not done else None)

if __name__=='__main__':
    results=[]
    for path in RUNS:
        seed=recorded(path)
        print(seed[-1],flush=True)
        cases=[]
        for k in range(15,20):
            result=branch(seed,k)
            print(k,result['done'],result['dock'],result['trace'][-3:],flush=True)
            cases.append(result)
        results.append(dict(prefix=seed[-1],branches=cases))
    (ROOT/'reports/return434.json').write_text(json.dumps(results,indent=1))
    assert all(r['done'] for x in results for r in x['branches'])
