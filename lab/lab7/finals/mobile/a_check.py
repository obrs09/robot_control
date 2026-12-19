"""Original V4.8 inputs end at a stationary pose. Simulate only the continuation."""
import json,math
from copy import deepcopy
from field import ROOT,setup
from navigation import Navigator
from straight import load_start
from survey import configure
from approach_check import drive_leg

path=ROOT/'evidence/a48'

def seed():
    f,h,r=setup(path/'config')
    prior=load_start(path/'config')
    configure(h,r,prior)
    nav=Navigator(f,h,r,trial=True,straight=prior)
    samples=[x for x in map(json.loads,(path/'robot.jsonl').read_bytes().splitlines()) if x['event']=='sample']
    assert len(samples)==2923
    for i,x in enumerate(samples,1):
        cmd=nav.tick(x['control_s'],x['odom'],x['ir'],x['flags'],False,x['tag'],ir_stamp=x['ir_stamp'],touch=x.get('touch'))
        assert math.dist(cmd,x['cmd'])<1e-7 and math.dist(nav.pose,x['pose'])<1e-7,i
        if i<len(samples):
            assert nav.state==x['state'],i
    assert nav.state=='corner_entry' and x['state']=='fault'
    return nav,cmd,x,[q['cmd'] for q in samples[-5:-1]]

def main():
    start=seed()
    n,cmd,x,_=deepcopy(start)
    nxt=n.tick(n.time+.05,x['odom'],x['ir'],x['flags'])
    print(n.state,nxt,n.decision)
    assert nxt[0]==0 and nxt[1]>0
    cases=[drive_leg(start,delay,inset,gain) for delay in (1,2,3,4) for inset in (0.,.02,.04) for gain in (1.,1.035)]
    blocked=drive_leg(start,2,.02,1.,blocked=True)
    report=dict(measured=dict(run='20261207-203251-4f49d80a',samples=2923,old=x['state'],new=start[0].state,
                              accepted_plan=start[0].corner_plan,stationary=start[0].decision),
                simulated=dict(first_tick=nxt,cases=cases,blocked=blocked))
    (ROOT/'reports/a49.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    print(sum(x['success'] for x in cases),len(cases),max(x['miss_m'] for x in cases),max(x['angle_deg'] for x in cases))
    print(next((x for x in cases if not x['success']),None))
    print(blocked)
    return int(not all(x['success'] for x in cases) or blocked['min_gap_m']<=0 or blocked['state']!='replan')
if __name__=='__main__':raise SystemExit(main())

