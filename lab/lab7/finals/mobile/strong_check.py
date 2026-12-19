"""V4.1 repeatable fault. Replay for attribution, then a separate geometric plant."""
from collections import deque
from copy import deepcopy
import json,math
from field import ROOT,setup
from navigation import Navigator
from straight import load_start
from survey import configure
from lane_check import drive
from replay import compare

path=ROOT/'evidence/strong41'

def trace(controller=Navigator):
    from snapshots import branch,step
    seed=branch('strong41')
    n,cmd,x,_=deepcopy(seed)
    out=[]
    for count,y in enumerate((u for u in map(json.loads,(path/'robot.jsonl').read_bytes().splitlines()) if u['event']=='sample'),1):
        if count<5520:continue
        if count>5520:cmd=step(n,y)
        if y['state']=='drive':
            out.append(dict(sample=count,old=y['cmd'],new=cmd,mode=(n.decision or {}).get('action'),
                            arc=(n.decision or {}).get('return_arc',False),odom=y['odom'],ir=y['ir']))
    assert count==5990
    tail=out[-68:]
    return seed,dict(recorded_feedback_only=True,recorded_odom_net_m=math.dist(tail[0]['odom'][:2],tail[-1]['odom'][:2]),
            first_old_pivot=next(x for x in out if x['old'][0]==0),
            old_zero=sum(x['old'][0]==0 for x in tail),new_zero=sum(x['new'][0]==0 for x in tail),
            old_feedback_terminal=n.reason,side_control=sum(x['mode']=='side_shift' for x in out),
            drive_frames=len(out),arcs=sum(x['arc'] for x in tail))

def scenarios(seed):
    return [drive(seed,k,g,d,5,intrusion=m,response=a)
            for k in [1,2,3,4] for a in [1.,1.30] for g in [2.,3.]
            for d in [-.008,0.,.008] for m in [.065,.075]]

if __name__=='__main__':
    seed,diag=trace()
    print(diag)
    rows=scenarios(seed)
    for label,data in [('strong_geometry',rows),('strong_replay',compare(path/'robot.jsonl')),('strong_commands',diag)]:
        (ROOT/'reports'/(label+'.json')).write_text(json.dumps(data,indent=2))
    print('total',len(rows),'success',sum(r['success'] for r in rows),'peak >= 494',sum(r['peak_ir']>=494 for r in rows),
          'max IR',max(r['peak_ir'] for r in rows),'min gap',min(r['gap'] for r in rows))
    fail=[r for r in rows if not r['success']]
    if fail:print(fail[0])
    raise SystemExit(int(bool(fail)))

