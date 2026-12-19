"""Measured A switch release, then simulated actuation and contact with a fixed plane."""
from exit426 import setup,configure,load_start,load,Navigator,Plant,DT,sample,ROOT
from math import cos,sin,dist
from copy import deepcopy
import json
from recovery import BACK,ZERO
import station

p=ROOT/'evidence/field425A'

def recorded():
    f,h,r=setup(p/'config')
    prior=load_start(p/'config')
    configure(h,r,prior)
    n=Navigator(f,h,r,straight=prior,trial=True,panels=load(p/'config'))
    prev=None
    rows=[json.loads(x) for x in (p/'robot.jsonl').read_bytes().splitlines()]
    ss=[q for q in rows if q['event']=='sample']
    for i,q in enumerate(ss):
        cmd=sample(n,q,prev)
        if q['state']!=n.state or dist(cmd,q['cmd'])>1e-7:break
        n.events.clear()
        prev=cmd
    assert n.state=='dock_space' and q['state']=='turn' and i+1==2512
    return n,cmd,q,ss[:i]

def branch(seed,j):
    original,cmd,q,h=seed
    n=deepcopy(original)
    b=Plant(j,n.field,n.h,n.route)
    b.x,b.y,b.yaw=q['pose']
    b.gap=n.field.clear(b.x,b.y)-n.h['radius']
    b.odo=list(q['odom'][:3])
    b.sensor=list(q['odom'])
    b.v,b.w=q['odom'][3:]
    b.ir,b.flags,b.ir_stamp=q['ir'],q['flags'],0.
    for row in h[-len(b.kernels[0]):]:b.inputs.appendleft(row['cmd'])
    t0=q['control_s']
    stamp=q['odom_stamp_ns']
    r=n.station_contact
    # Approximate the contact face by the measured release plane. This
    # cannot identify the physical fixture or the shape of the basket.
    ux,uy=cos(b.yaw),sin(b.yaw)
    wall=b.x*ux+b.y*uy+r['space_m']
    out=dict(profile=j,initial_back_m=r['backed'],track=r['plan'],states=[])
    gap=1.
    for k in range(1,801):
        b.advance(cmd)
        o,ir,flags,tag=b.sense(k,n.wanted_tag())
        if k%b.tape['length'] in b.odom_ticks:stamp=q['odom_stamp_ns']+int(k*DT*1e9)
        old=n.state
        separation=wall-b.x*ux-b.y*uy
        if old=='turn' and n.i==4:gap=min(gap,separation)
        cmd=n.tick(t0+k*DT,o,ir,flags,b.hit,tag,touch='both' if separation<=0 else None,
                   ir_stamp=t0+b.ir_stamp,odom_stamp_ns=stamp,
                   odom_frames=q['odom_frames'],previous_cmd=cmd)
        if cmd==BACK:assert station.can_back(n)
        if old!=n.state:
            out['states'].append([round(k*DT,2),n.i+1,n.state,n.reason])
            if n.i==4 and n.state=='turn':
                out.update(back_m=r['backed'],release_space_m=r['space_m'],extra_m=r['backed']-out['initial_back_m'])
        if b.hit or n.state=='fault' or (n.i==5 and n.leg_fixes>=3 and n.travel>.1):break
    out.update(min_pivot_gap_m=gap,leg=n.i+1,fixes=n.leg_fixes,hit=b.hit,final=n.state)
    return out

if __name__=='__main__':
    seed=recorded()
    rows=[branch(seed,j) for j in range(15,20)]
    (ROOT/'reports/space426.json').write_text(json.dumps(rows,indent=1))
    for d in rows:print(d['profile'],d.get('back_m'),d.get('release_space_m'),d['leg'],d['final'],d['states'][-2:])
    assert all(.018<=x['release_space_m']<=x['back_m']<=x['track']['limit_m']
               and not x['hit'] and x['min_pivot_gap_m']>0 and x['leg']==6 and x['fixes']>=3 for x in rows)
