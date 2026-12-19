"""Snapshot tests at recorded decisions. Only simulated feedback follows changed commands."""
from collections import deque
from math import dist,hypot
import gzip,json
from field import Field,ROOT
from navigation import Navigator
from visual import Fusion
from references import References
from tail import WheelTail
from closing import ClosingWall
from wheel_stream import PivotStream
from empirical import Plant,DT
from copy import deepcopy

def decode(d):
    if 'kind' not in d:return d
    k=d['kind']
    if k=='deque':return deque(d['items'],maxlen=d['size'])
    if k=='set':
        return {(tuple(x),tag,angle) for x,tag,angle in d['items']}
    if 'fields' not in d:return d
    cls={c.__name__:c for c in (Navigator,Fusion,References,WheelTail,ClosingWall,PivotStream,Field)}[k]
    n=cls.__new__(cls)
    vars(n).update(d['fields'])
    if cls is Navigator:
        n.leg=n.route['legs'][n.i]
        n.filter.field=n.field
        n.forward_integral=n.travel
        n.stream.frames=tuple(n.stream.frames) if n.stream.frames else None
        if n.stream.raw:n.stream.raw=tuple(n.stream.raw)
        if n.return_pivot:
            n.return_pivot['turn_m']=0.
        n.exit_pending=n.i>0 and bool(n.leg.get('tag')) and not n.leg_fixes
    return n

def sample(n,row,prior):
    if row.get('departure'):n.departure=row['departure']
    return n.tick(row['control_s'],row['odom'],row['ir'],row['flags'],tag=row.get('tag'),touch=row.get('touch'),
                  touch_speed_proof=row.get('touch_speed_proof'),watchdog=row.get('watchdog'),
                  ir_stamp=row['ir_stamp'],odom_stamp_ns=row['odom_stamp_ns'],odom_frames=row['odom_frames'],
                  previous_cmd=prior)

def prefix(label):
    d=json.loads(gzip.decompress((ROOT/'evidence/stops423'/(label+'.json.gz')).read_bytes()),object_hook=decode)
    n=d['state']
    prior=d['previous'][-1]['cmd'] if d['previous'] else (0.,0.)
    for i,q in enumerate(d['samples']):
        cmd=sample(n,q,prior)
        if n.state!=q['state'] or dist(cmd,q['cmd'])>1e-7:break
        prior=cmd
        n.events.clear()
    return n,cmd,q,d['previous']+d['samples'][:i],d['source']

def branch(seed,index=19,omit=None):
    original,cmd,q,history,source=seed
    n=deepcopy(original)
    b=Plant(index,n.field,n.h,n.route,omit)
    b.x,b.y,b.yaw=q['pose']
    b.gap=n.field.clear(b.x,b.y)-n.h['radius']
    b.odo=list(q['odom'][:3])
    b.sensor=list(q['odom'])
    b.v,b.w=q['odom'][3:]
    b.ir,b.flags,b.ir_stamp=q['ir'],q['flags'],0.
    for row in history[-len(b.kernels[0]):]:b.inputs.appendleft(row['cmd'])
    t0=q['control_s']
    stamp=q['odom_stamp_ns']
    states=[[0.,n.i+1,n.state,n.reason]]
    first=n.i
    initial=n.travel
    first_forward=None
    for k in range(1,1301):
        b.advance(cmd)
        o,ir,flags,tag=b.sense(k,n.wanted_tag())
        if k%b.tape['length'] in b.odom_ticks:stamp=q['odom_stamp_ns']+int(k*DT*1e9)
        old=n.state
        cmd=n.tick(t0+k*DT,o,ir,flags,b.hit,tag,ir_stamp=t0+b.ir_stamp,
                   odom_stamp_ns=stamp,odom_frames=q['odom_frames'],previous_cmd=cmd)
        if first_forward is None and cmd[0]>0:
            first_forward=dict(time=k*DT,fixes=n.leg_fixes,leg=n.i+1,
                               after_turn=n.last_exposure is not None and n.last_exposure>=n.enter)
        if n.state!=old:states.append([round(k*DT,2),n.i+1,n.state,n.reason])
        if b.hit or n.state in ('fault','done') or n.i>first and n.leg_fixes and n.travel>.1:break
        if n.state=='replan' and n.time-n.enter>9:break
    return dict(source=source,index=index,first_forward=first_forward,first_t=q['control_s'],old=q['cmd'],new=seed[1],
                states=states,final=n.state,leg=n.i+1,travel=n.travel,fixes=n.leg_fixes,
                hit=b.hit,minimum_gap=b.gap,estimate=n.pose,model_pose=[b.x,b.y,b.yaw],
                first_confirmation=any(e['reason']=='fresh exit observations, finish existing return' for e in n.events))

if __name__=='__main__':
    out={}
    for name in ('Astart','Bend','Bretry','Creturn','Tag3','Conflict'):
        seed=prefix(name)
        n,cmd,q,history,source=seed
        print(name,n.state,cmd,q['control_s'],n.reason)
        out[name]=[branch(seed,k) for k in range(15,20)]
        d=out[name][-1]
        print(d['states'][:14],d['final'],d['fixes'])
    out['occluded']=branch(prefix('Creturn'),19,'5')
    (ROOT/'reports/decisions424.json').write_text(json.dumps(out,indent=1))
    for name,leg in dict(Astart=6,Bend=11,Bretry=11,Creturn=14,Tag3=9,Conflict=9).items():
        for r in out[name]:
            assert not r['hit'] and r['leg']==leg and r['minimum_gap']>0, (name,r)
            if leg==9:assert r['final']=='dwell',r
            else:assert r['final']=='drive' and r['fixes'] and r['travel']>.1,r
            if name=='Creturn':assert r['first_confirmation'],r
    assert out['occluded']['final'] in ('look_fix','look_review') and not out['occluded']['first_confirmation']
    assert out['occluded']['first_forward'] is None and not out['occluded']['hit']

