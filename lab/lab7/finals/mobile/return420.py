"""Isolate the actual 4.19 search-to-turn decision, then simulate new feedback."""
from copy import deepcopy
from math import dist,cos,sin,hypot,degrees
from collections import Counter
from field import ROOT,setup,wrap
import json
from survey import configure
from panels import load
from straight import load_start
from navigation import Navigator
from pivot419 import feed
from empirical import Plant,model,DT
from replay import compare

FOLDER=ROOT/'evidence/field419'
LOG=FOLDER/'robot.jsonl'

def incident():
    rows=[r for r in map(json.loads,LOG.read_bytes().splitlines()) if r['event']=='sample']
    # V4.24 now changes the earlier exit. Restore the verified pre-decision
    # state to isolate the original sample and its actual controller inputs.
    from decisions424 import prefix
    n,cmd,q,_,_=prefix('Search419')
    i=3117
    assert q==rows[i]
    assert len(rows)==3136 and i+1==3118 and n.i==6 and n.state=='turn' and cmd[1]<0
    return n,cmd,i,rows

def branch(seed,index,blind=False,offset=0.,limit=.5,restore=False):
    ancestor,cmd,i,rows=seed
    n=deepcopy(ancestor)
    q=rows[i]
    b=Plant(index,n.field,n.h,n.route,'2' if blind else None)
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
        o,ir,flags,tag=b.sense(k,n.leg.get('tag'))
        if k%b.tape['length'] in b.odom_ticks:
            stamp=q['odom_stamp_ns']+int(k*DT*1e9)
        elif k==1:stamp=q['odom_stamp_ns']
        old=n.state
        cmd=n.tick(t0+k*DT,o,ir,flags,b.hit,tag,ir_stamp=t0+b.ir_stamp,
                   odom_stamp_ns=stamp,odom_frames=q['odom_frames'],previous_cmd=cmd)
        if n.state!=old:transitions.append([round(k*DT,2),n.i+1,n.state,n.reason])
        if cmd[0]>0 and first is None:first=[n.leg_fixes,n.time-t0]
        if b.hit or n.state=='fault' or n.i>6 or (n.i==6 and n.travel>limit and n.leg_fixes>=3):break
        if blind and n.state=='replan' and n.time-n.enter>1.:
            if not restore:break
            b.omit=None
    return dict(index=index,blind=blind,offset=offset,transitions=transitions,first=first,
                result=n.state,reason=n.reason,fixes=n.leg_fixes,contact=b.hit,gap=b.gap,
                estimated=n.pose,truth=(b.x,b.y,b.yaw),travel=n.travel,
                success=bool(not b.hit and n.i==6 and n.state=='drive' and n.leg_fixes>=3
                             and first and first[0]>=1 and n.travel>limit and b.gap>0))
def main():
    seed=incident()
    n,cmd,i,rows=seed
    out=dict(replay=compare(LOG),handoff=n.join_plan,old_end=rows[-1]['errors'])
    out['branches']=[branch(seed,j) for j in range(len(model()['profiles']))]
    out['blind']=branch(seed,19,True)
    out['restored']=branch(seed,19,True,restore=True)
    print(out['handoff'])
    print(Counter((q['success'],q['result'],q['reason']) for q in out['branches']))
    print(next((q for q in out['branches'] if not q['success']),out['branches'][0]))
    print(out['blind'])
    (ROOT/'reports/return420.json').write_text(json.dumps(out,indent=1))
    assert all(d['success'] for d in out['branches'])
    assert out['restored']['success'] and any(q[2]=='replan' for q in out['restored']['transitions'])
    assert out['blind']['result']=='replan' and out['blind']['first'] is None
if __name__=='__main__':main()
