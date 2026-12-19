"""Reproduce only the recorded prefix; switch to simulated sensors on divergence."""
from decisions424 import sample,ROOT,branch
from copy import deepcopy
from math import dist,degrees
import json
from field import setup,wrap
from navigation import Navigator
from survey import configure
from straight import load_start
from panels import load

p=ROOT/'evidence/field427'
ss=[q for q in map(json.loads,(p/'robot.jsonl').read_bytes().splitlines()) if q['event']=='sample']

def recorded(early=False):
    # Re-enter at the recorded leg after earlier, now removed pivot pauses.
    from field_state433 import restore
    n,prior,start=restore(p.name,ss)
    for i in range(start,len(ss)):
        q=ss[i]
        if early and n.i==7 and n.state=='drive':return n,prior,i
        cmd=sample(n,q,prior)
        if q['state']!=n.state or dist(cmd,q['cmd'])>1e-7:return n,cmd,i
        n.events.clear()
        prior=cmd
    raise AssertionError('no change in replay')

def check():
    n,cmd,i=recorded()
    e=n.events[-1]
    report=dict(sample=i+1,run='20261209-153902-6fc26c27',old=ss[i]['cmd'],new=cmd,event=e,branches=[])
    # Commands are identical until the first nonzero output. Continue
    # feeding the real stationary data up to that point only.
    test=deepcopy(n)
    prev=cmd
    for k in range(i+1,len(ss)):
        prev=sample(test,ss[k],prev)
        if dist(prev,ss[k]['cmd'])>1e-7:
            report['first_motor_change']=dict(t=ss[k]['control_s'],sample=k+1,cmd=prev,
                fixes=test.leg_fixes,pose=test.pose,state=test.state,vision=test.vision)
            print(report['first_motor_change'])
            break
    assert 'first_motor_change' in report
    for hypothesis,offset in [('prior',0.),('encoders',e['correction_rad']),('camera',e['optical_rad'])]:
        q=deepcopy(ss[i])
        q['pose'][2]=wrap(q['pose'][2]+offset)
        for j in range(15,20):
            b=branch((n,cmd,q,ss[:i],report['run']),j)
            goal=n.route['legs'][8]
            d=dist(b['model_pose'][:2],goal['to'])
            a=abs(degrees(wrap(b['model_pose'][2]-goal['angle'])))
            first=b['first_forward']
            ok=bool(first and first['leg']==8 and first['fixes'] and first['after_turn']
                  and not b['hit'] and b['minimum_gap']>0 and b['final']=='dwell' and b['leg']==9
                  and d<=.018 and a<=4.)
            b.update(hypothesis=hypothesis,dock_m=d,dock_deg=a,passed=ok)
            report['branches'].append(b)
            print(hypothesis,j,ok,round(1000*d,2),round(a,2),first)
    (ROOT/'reports/crossing428.json').write_text(json.dumps(report,indent=1))
    assert all(b['passed'] for b in report['branches'])

if __name__=='__main__':check()

