"""Measured A departure to the first changed command, then simulated feedback."""
from copy import deepcopy
from math import dist
from collections import Counter
from field import ROOT,setup
import json
from survey import configure
from panels import load
from straight import load_start
from navigation import Navigator
from pivot419 import feed
from empirical import Plant,model,DT
from replay import compare

FOLDER=ROOT/'evidence/field421'
LOG=FOLDER/'robot.jsonl'

# Historical fixture only. Reproduce the old post-release handoff so
# this test still reaches the later, independent route-verification event.
from unittest.mock import patch
@patch('station.needs_turn_space',lambda n:False)
def incident():
    rows=[r for r in map(json.loads,LOG.read_bytes().splitlines()) if r['event']=='sample']
    f,h,r=setup(FOLDER/'config')
    prior=load_start(FOLDER/'config')
    configure(h,r,prior)
    n=Navigator(f,h,r,straight=prior,trial=True,panels=load(FOLDER/'config'))
    cmd=(0.,0.)
    for i,q in enumerate(rows):
        if q.get('departure'):n.departure=q['departure']
        cmd=feed(n,q,cmd)
        if n.state!=q['state'] or dist(q['cmd'],cmd)>1e-7:break
        n.events.clear()
    assert len(rows)==3492 and i+1==3136 and n.i==4 and n.state=='drive' and cmd[0]>0
    return n,cmd,i,rows

def branch(seed,index,blind=False,offset=0.,limit=.5,restore=False):
    ancestor,cmd,i,rows=seed
    n=deepcopy(ancestor)
    q=rows[i]
    b=Plant(index,n.field,n.h,n.route,'1' if blind else None)
    b.x,b.y,b.yaw=q['pose']
    b.y+=offset
    b.gap=n.field.clear(b.x,b.y)-n.h['radius']
    b.odo=list(q['odom'][:3])
    b.sensor=list(q['odom'])
    b.odom_ns=q['odom_stamp_ns']
    b.v,b.w=q['odom'][3:]
    b.ir,b.flags,b.ir_stamp=q['ir'],q['flags'],0.
    for row in rows[i-len(b.kernels[0]):i]:b.inputs.appendleft(row['cmd'])
    t0=q['control_s']
    transitions=[]
    first=None
    for k in range(1,701):
        b.advance(cmd)
        o,ir,flags,tag=b.sense(k,n.wanted_tag())
        if k%b.tape['length'] in b.odom_ticks:
            stamp=q['odom_stamp_ns']+int(k*DT*1e9)
        elif k==1:stamp=q['odom_stamp_ns']
        old=n.state
        cmd=n.tick(t0+k*DT,o,ir,flags,b.hit,tag,ir_stamp=t0+b.ir_stamp,
                   odom_stamp_ns=stamp,odom_frames=q['odom_frames'],previous_cmd=cmd)
        if n.state!=old:transitions.append([round(k*DT,2),n.i+1,n.state,n.reason])
        if n.i==5 and cmd[0]>0 and first is None:first=[n.leg_fixes,n.time-t0]
        if b.hit or n.state=='fault' or n.i>5 or (n.i==5 and n.travel>limit and n.leg_fixes>=3):break
        if n.state=='replan' and n.time-n.enter>1.:
            if not restore:break
            b.omit=None
    return dict(index=index,blind=blind,offset=offset,transitions=transitions,first=first,
                uncertainty=n.uncertainty,sigma=n.filter.motion_sigma(),errors=n.errors(),result=n.state,reason=n.reason,fixes=n.leg_fixes,contact=b.hit,gap=b.gap,
                estimated=n.pose,truth=(b.x,b.y,b.yaw),travel=n.travel,
                success=bool(not b.hit and n.i==5 and n.state=='drive' and n.leg_fixes>=3
                             and first and first[0]>=1 and n.travel>limit and b.gap>0))

def main():
    seed=incident()
    n,cmd,i,rows=seed
    pivot=n.return_pivot
    residual=n.path_s-pivot['drive_m']-dist(n.pose[:2],pivot['drive'][:2])
    out=dict(replay=compare(LOG),pivot=pivot,straight_error_m=residual,
             old_error_m=n.path_s-pivot['start_m']-dist(n.pose[:2],pivot['departure'][:2]))
    out['branches']=[branch(seed,j) for j in range(len(model()['profiles']))]
    out['blind']=branch(seed,19,True)
    out['restored']=branch(seed,19,True,restore=True)
    print(pivot,residual)
    print(Counter((q['success'],q['result'],q['reason']) for q in out['branches']))
    print(next((q for q in out['branches'] if not q['success']),out['branches'][0]))
    print(out['blind'])
    (ROOT/'reports/return422.json').write_text(json.dumps(out,indent=1))
    assert all(b['success'] for b in out['branches'])
    assert out['blind']['result']=='replan' and out['blind']['first'] is None
    assert out['restored']['success'] and any(t[2]=='replan' for t in out['restored']['transitions'])
if __name__=='__main__':main()
