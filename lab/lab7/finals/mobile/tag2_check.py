"""Compare steering at the actual entry to recovery, with frozen pre-tick state."""
from snapshots import step,load
from replay import compare
from field import ROOT
from copy import deepcopy
import json

source=ROOT/'evidence/tag2_44/robot.jsonl'
def replay():
    n,x=load('tag2_44')
    n.refresh_at=n.time
    n.refresh_fixes=n.leg_fixes
    a=step(n,dict(x,tag=None))
    assert n.state=='drive' and a[0]>0 and a[1]>0 and n.refresh_at is None
    original=load('tag2_44')[0]
    cmd=step(original,x)
    assert cmd==a
    rows=[json.loads(line) for line in source.read_bytes().splitlines()]
    samples=[r for r in rows if r['event']=='sample']
    last=samples[-1]
    # Control-only snapshot. No claim that the new trajectory reaches it.
    m=deepcopy(original)
    m.x,m.y,m.yaw=last['pose']
    m.rolling_pass=None
    m.sensor_history.clear()
    m.ir_stamp=m.time=last['control_s']
    z=[max(0.,u-b)/g/r for u,b,g,r in zip(last['ir'],m.h['ir_baseline'],m.h['ir_gain'],m.ratios)]
    end=m.arbitrate(z,last['flags'],*m.errors(),.04,last['odom'][4],last['odom'][3])
    report=dict(scope='Independent state injections. No measured outcomes for V4.6.',
        run='20261207-195346-199f36cc',full_replay=compare(source)['first_difference'],
        contact_events=sum(y['event']=='contact' for y in rows),
        trigger=dict(t=x['control_s'],old=x['cmd'],new=a,mode=original.decision,fixes=original.leg_fixes),
        isolated_last_steering=dict(t=last['control_s'],pose=last['pose'],raw=last['ir'],flags=last['flags'],
                                   old=last['cmd'],new=end,mode=m.decision))
    for r in samples:
        if r['control_s']<=x['control_s']:continue
        step(original,r)
        if original.state in ('replan','fault'):break
    report['forced_old_feedback']=dict(at=original.time,state=original.state,reason=original.reason,
        fixes=original.leg_fixes,note='V4.4 odometry includes the old brake and pivot despite new translation requests.')
    return n,x,report

if __name__=='__main__':
    _,_,r=replay()
    out=json.dumps(r,indent=2)
    print(out)
    (ROOT/'reports/tag2_46.json').write_text(out,encoding='utf8')


