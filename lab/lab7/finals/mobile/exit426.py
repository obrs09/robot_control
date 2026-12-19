"""Reproduce the real B exit; simulated feedback starts at command divergence."""
from decisions424 import sample,ROOT
from copy import deepcopy
from math import dist,cos,sin,atan2,hypot,degrees
from statistics import median
from unittest.mock import patch
import json
from field import setup,wrap,crossed
from navigation import Navigator
from survey import configure
from straight import load_start
from panels import load
from empirical import Plant,DT
import station

p=ROOT/'evidence/field425'
rows=[json.loads(s) for s in (p/'robot.jsonl').read_bytes().splitlines()]
ss=[q for q in rows if q['event']=='sample']

def recorded():
    # Re-enter at the recorded leg after earlier, now removed pivot pauses.
    from field_state433 import restore
    n,prior,start=restore(p.name,ss)
    for i in range(start,len(ss)):
        q=ss[i]
        cmd=sample(n,q,prior)
        if q['state']!=n.state or dist(cmd,q['cmd'])>1e-7:break
        n.events.clear()
        prior=cmd
    return n,cmd,i

def branch(seed,j,scenario='yaw'):
    n,cmd,i=deepcopy(seed)
    q=ss[i]
    b=Plant(j,n.field,n.h,n.route,'5' if scenario=='missing' else None)
    b.x,b.y,b.yaw=q['pose']
    # Sensitivity experiment, not a measurement of physical yaw.
    bias=median(x[2] for x in n.heading_check['views'])
    if scenario=='yaw':b.yaw=wrap(b.yaw+bias)
    b.gap=n.field.clear(b.x,b.y)-n.h['radius']
    b.odo=list(q['odom'][:3])
    b.sensor=list(q['odom'])
    b.v,b.w=q['odom'][3:]
    b.ir,b.flags,b.ir_stamp=q['ir'],q['flags'],0.
    for row in ss[i-len(b.kernels[0]):i]:b.inputs.appendleft(row['cmd'])
    t0=q['control_s']
    stamp=q['odom_stamp_ns']
    states=[]
    first=None
    correction=None
    dock=None
    for k in range(1,3601):
        b.advance(cmd)
        o,ir,flags,tag=b.sense(k,n.wanted_tag())
        if k%b.tape['length'] in b.odom_ticks:stamp=q['odom_stamp_ns']+int(k*DT*1e9)
        old=n.state
        if old=='dwell' and t0+k*DT-n.enter>=30:n.departure=station.prompt(n)
        cmd=n.tick(t0+k*DT,o,ir,flags,b.hit,tag,ir_stamp=t0+b.ir_stamp,
                   odom_stamp_ns=stamp,odom_frames=q['odom_frames'],previous_cmd=cmd)
        if n.state!=old:states.append([round(k*DT,2),n.i+1,n.state,n.reason])
        if first is None and cmd[0]>0:first=[round(k*DT,2),n.leg_fixes,degrees(wrap(b.yaw-n.angle))]
        if n.heading_check and n.heading_check.get('shift'):correction=degrees(n.heading_check['shift'])
        if n.state=='dwell' and dock is None:dock=[dist((b.x,b.y),n.leg['to']),degrees(abs(wrap(b.yaw-n.angle)))]
        if b.hit or n.state in ('fault','done') or n.state=='replan' and n.time-n.enter>9:break
    for _ in range(len(b.kernels[0])+3):b.advance((0.,0.))
    ok=bool(n.state=='done' and not b.hit and b.gap>0 and crossed(n.field,n.h,b.x,b.y)
            and abs(b.v)<.012 and abs(b.w)<.055 and dock and dock[0]<=.018 and dock[1]<=4)
    return dict(profile=j,scenario=scenario,passed=ok,first=first,correction=correction,initial_hypothesis_deg=degrees(bias),
                states=states,dock=dock,leg=n.i+1,state=n.state,reason=n.reason,hit=b.hit,min_gap=b.gap,
                tail=n.tail.status(),pose=n.pose,truth=(b.x,b.y,b.yaw),fixes=n.leg_fixes)

if __name__=='__main__':
    seed=recorded()
    with patch('navigation.exit_heading',lambda *a:None):
        baseline=recorded()
    out={}
    for key,(n,cmd,i) in [('new',seed),('wheel_only_change',baseline)]:
        out[key]=dict(sample=i+1,t=ss[i]['control_s'],old=ss[i]['cmd'],new=cmd,progress=n.tail.progress,heading=n.heading_check)
        print(key,out[key])
    for case in ('yaw','missing','nominal'):
        out[case]=[branch(seed,j,case) for j in range(15,20)]
        print(case,[(r['profile'],r['correction'],r['first'],r['state'],r['leg'],r['reason'],r['dock']) for r in out[case]])
    (ROOT/'reports/exit426.json').write_text(json.dumps(out,indent=1))
    assert all(r['passed'] for key in ('yaw','nominal','missing') for r in out[key])
    assert all(r['correction']<0 and r['first'][1]>0 for r in out['yaw'])
    assert all(r['correction'] is None for key in ('nominal','missing') for r in out[key])

