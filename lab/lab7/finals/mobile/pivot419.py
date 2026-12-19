"""Real 4.18 turn failure, then controlled odometry faults on the full course."""
from concurrent.futures import ProcessPoolExecutor
from math import dist, degrees, pi
from collections import Counter
import json
from field import ROOT, setup, crossed, wrap
from identify import DATA,load,unique,travel,stats
from empirical import drive,model
from navigation import Navigator
from straight import load_start
from survey import configure
import panels
from replay import compare
from wheel_stream import relative,delta

SRC=ROOT/'evidence/field418'
LOG=SRC/'robot.jsonl'
RUN='20261208-161458-71c96c9d'
def pivot_stats():
 roll=[]
 manifest=json.loads((DATA/'manifest.json').read_bytes())['runs']
 sources=[p for p in sorted(DATA.glob('*.gz')) if '.tape.' not in p.name and manifest[p.stem]['timestamped']][:15]
 for path in sources:
  q=unique(load(path),9)
  for a,b in zip(q,q[1:]):
   if b[2]!='turn' or a[2]!='turn' or not a[3][1]:continue
   dt=(b[9]-a[9])*1e-9
   if not .05<=dt<=.15:continue
   p,r=a[4],b[4];da=wrap(r[2]-p[2]);ds=dist(p[:2],r[:2])
   if abs(da)>.26 or ds>.055:continue
   roll.append([dt,abs(r[3]),abs(r[4]),abs(da),ds,abs(da-(r[4]+p[4])*dt*.5),abs(travel(p,r)-(r[3]+p[3])*dt*.5)])
 return {k:stats(column) for k,column in zip(('dt','v','w','yaw','ds','err_yaw','err_s'),zip(*roll))}

def history():
    rows=[json.loads(s) for s in LOG.read_bytes().splitlines()]
    return [q for q in rows if q['event']=='sample'],[q for q in rows if q['event']=='odom_after_stop']

def seed():
    rows,after=history()
    f,h,r=setup(SRC/'config')
    prior=load_start(SRC/'config')
    configure(h,r,prior)
    n=Navigator(f,h,r,straight=prior,trial=True,panels=panels.load(SRC/'config'))
    cmd=(0.,0.)
    for q in rows[:-1]:
        cmd=feed(n,q,cmd)
        assert n.state==q['state'] and dist(cmd,q['cmd'])<1e-7
        n.events.clear()
    return n,rows[-1],cmd,after

def feed(n,q,cmd):
    return n.tick(q['control_s'],q['odom'],q['ir'],q['flags'],False,q.get('tag'),
                  ir_stamp=q['ir_stamp'],touch=q.get('touch'),odom_stamp_ns=q['odom_stamp_ns'],
                  odom_frames=q['odom_frames'],previous_cmd=cmd)

class Jump:
    """Distort only published absolute pose, never speed, geometry or commands."""
    def __init__(self,kind,step):
        self.kind=kind
        self.step=step
        self.injected=None
        self.events=[]
        self.prior=None
        self.prior_stamp=None
        self.fixes=0
    def __call__(self,n,o,stamp,cmd):
        if self.injected is None and self.prior_stamp!=stamp and n.i==2 and n.state=='turn' and cmd[1]>0 and o[4]>.055:
            self.injected=stamp
            self.anchor=o[:3]
            self.rebased=relative(*self.step,self.prior)
            self.dt=(stamp-self.prior_stamp)*1.e-9
        self.prior=o[:3]
        self.prior_stamp=stamp
        if self.injected and (self.kind=='persistent' or self.injected==stamp):
            return [*relative(self.anchor,o,self.rebased),*o[3:]]
        return o
    def observe(self,n,cmd):
        if n.stream.event:self.events.append(dict(n.stream.event,cmd=cmd,t=n.time))
        if n.i==2:self.fixes=max(self.fixes,n.leg_fixes)

def exercise(job):
    i,kind,step=job
    change=Jump(kind,step)
    d=drive(i,'survey',disturbance=change)
    f,h,_=setup()
    x,y,a=d['final_truth']
    ok=(change.injected is not None and len(change.events)==3 and change.fixes>=3
        and change.events[0]['cmd'][1]>0 and d['result']=='done' and not d['contact']
        and d['leg']==14 and d['minimum_gap']>0 and d['stationary']
        and crossed(f,h,x,y) and abs(x)<=.055 and abs(degrees(wrap(a+pi/2)))<=2.
        and list(d['docks'])==list('ABC') and all(m<=.018 and deg<=4. for m,deg in d['docks'].values()))
    return dict(index=i,kind=kind,ok=ok,events=change.events,fixes=change.fixes,
                dt=getattr(change,'dt',None),result=d['result'],leg=d['leg'],reason=d['reason'],
                contact=d['contact'],gap=d['minimum_gap'],docks=d['docks'],end=d['final_truth'])

def main():
    rows,after=history()
    step=[q['odom'] for q in rows[-2:]]
    out=compare(LOG)
    diff=out['first_difference']
    assert diff['sample']==len(rows)==1482 and diff['new']==(0.,.38)
    print(diff)
    tail=[step[-1]]+[q['odom'] for q in after]
    out.update(run=RUN,training=pivot_stats(),after_stop_steps=[delta(a,b) for a,b in zip(tail,tail[1:])])
    cases=[(i,k,step) for i in range(len(model()['profiles'])) for k in ('persistent','single')]
    with ProcessPoolExecutor(max_workers=7) as pool:out['injected']=list(pool.map(exercise,cases))
    print(Counter((d['kind'],d['ok'],d['result'],d['reason']) for d in out['injected']))
    print([(d['index'],d['kind'],d['dt'],d['leg'],d['reason']) for d in out['injected'] if not d['ok']])
    (ROOT/'reports/pivot419.json').write_text(json.dumps(out,indent=1))
    assert all(d['ok'] for d in out['injected'])

if __name__=='__main__':main()
