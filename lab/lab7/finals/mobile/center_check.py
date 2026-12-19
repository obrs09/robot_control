"""Use the first measured decision and then independent physical feedback."""
import json,math,statistics
from copy import deepcopy
from field import ROOT,setup
from straight import load_start
from survey import configure
from navigation import Navigator
from lane_check import drive

folder=ROOT/'evidence/tag2_47'
def branches():
    cfg=folder/'config'
    f,h,r=setup(cfg)
    prior=load_start(cfg)
    configure(h,r,prior)
    n=Navigator(f,h,r,trial=True,straight=prior)
    samples=[x for x in map(json.loads,(folder/'robot.jsonl').read_bytes().splitlines()) if x['event']=='sample']
    new=None
    def tick(nav,x):
        return nav.tick(x['control_s'],x['odom'],x['ir'],x['flags'],False,x.get('tag'),
                        ir_stamp=x['ir_stamp'],touch=x.get('touch'))
    for i,x in enumerate(samples):
        if x['leg']==7 and new is None:
            new=deepcopy(n)
            new.field=setup(ROOT/'evidence'/'pre412')[0]
            new.filter.field=new.field
        old_cmd=tick(n,x)
        assert math.dist(old_cmd,x['cmd'])<1.e-7 and n.state==x['state']
        if new is None:continue
        cmd=tick(new,x)
        if math.dist(cmd,old_cmd)>1.e-7 or n.state!=new.state:
            assert x['leg']==7 and x['tag'][0]=='2'
            history=[p['cmd'] for p in samples[i-4:i]]
            first=[p['tag'] for p in samples[:i+1] if p['leg']==7 and p['tag'] and p['state']=='drive']
            obs=statistics.median(math.atan2(v,u) for _,u,v,_ in first)
            result=dict(sample=i+1,t=x['control_s'],measurements=len(first),bearing_deg=math.degrees(obs),
                        old=dict(tag=n.field.tags['2'][:2],pose=n.pose,cmd=old_cmd),
                        new=dict(tag=new.field.tags['2'][:2],pose=new.pose,cmd=cmd))
            return (n,old_cmd,x,history),(new,cmd,x,history),result
    raise AssertionError('No new decision')

def main():
    old,new,r=branches()
    # Both controllers face the SAME physical landmark on the red wall.
    # Only the navigation map changes. Initial yaw follows the recorded
    # bearing and the specified initial displacement. Vary it independently.
    tx,ty=.252,1.25
    cases=[]
    for dy in (-.012,0.,.012):
        for yaw_bias in (-.01,.01):
            for delay in (1,4):
                for k,g in ((0,1.),(5,3.)):
                    x,y=-2.77,1.25+dy
                    a=math.atan2(ty-y,tx-x)-math.radians(r['bearing_deg'])+yaw_bias
                    row=dict(initial=[x,y,a],delay=delay,side=k,gain=g)
                    for key,seed in [('old',old),('new',new)]:
                        row[key]=drive(seed,delay,g,0.,side=k,physical_tag=(tx,ty),physical_pose=(x,y,a))
                    cases.append(row)
    r.update(scope='Initial commands replayed. Subsequent leg 7 feedback is simulated, not measured.',
             cases=cases,completed={key:sum(c[key]['success'] for c in cases) for key in ['old','new']})
    (ROOT/'reports/center48.json').write_text(json.dumps(r,indent=2),encoding='utf8')
    print(r['sample'],r['old'],r['new'],r['completed'],len(cases))
    print(next((c['new'] for c in cases if not c['new']['success']),'all new cases passed'))
    return int(not all(c['new']['success'] for c in cases))

if __name__=='__main__':
    raise SystemExit(main())

