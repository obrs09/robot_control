"""Training-only panel calibration. Raw values are logged for reproducible replay."""
import json
from math import cos,sin,hypot,atan2,isfinite,pi
from statistics import median
from field import ROOT,wrap

def calibrate(model,f,r):
    rows=[p for p in model['profiles'] if p['part']=='train']
    panels={}
    for key,leg in [('3','1'),('4','2'),('6','3'),('1','6'),('2','7')]:
        data=[p for p in rows if leg in p['range_per_wheel']]
        g=median(p['range_per_wheel'][leg] for p in data)
        a=median(p['axis_bias'][leg] for p in data)
        panels[key]=dict(scale=g,bearing=a,runs=len(data),
              bearing_mad=median(abs(p['axis_bias'][leg]-a) for p in data),
              scale_mad=median(abs(p['range_per_wheel'][leg]-g) for p in data))
    x,y,yaw=r['start']
    tx,ty=f.tags['3'][:2]
    # Rebuilding learned parameters must not move the training reference
    # when the next competition route changes.
    near=model.get('panel_baseline_m',r['legs'][0]['length'])
    panels['3'].update(start_range=hypot(tx-x,ty-y),baseline=near,
                      observed=median(p['initial_range'] for p in rows),
                      bearing_at_X=wrap(median(p['initial_bearing'] for p in rows)
                                       -atan2(ty-y,tx-x)+yaw*pi/180))
    actions=[]
    for label,deltas in model['pulses'].items():
        speed,count=map(float,label.split('/'))
        if len(deltas)>1 and min(deltas)>=.0035 and speed*count*.05<=.064:
            actions.append((count,speed))
    count,speed=min(actions)
    ratios=model['spin_ratios']
    return dict(trim=[speed,int(count)],spin=median(ratios),spin_spread=max(ratios)-min(ratios),source=[p['run'] for p in rows],panels=panels)

def load(folder=ROOT/'config'):
    data=json.loads((folder/'observations.json').read_bytes())
    speed,ticks=data['trim']
    if (not .14<=speed<=.4 or type(ticks)!=int or not 1<=ticks<=4 or speed*ticks*.05>.064
            or not .95<=data['spin']<=1.05 or not 0<data['spin_spread']<.05
            or set(data['panels'])!=set('12346')):
        raise ValueError('Invalid calibration or trim envelope')
    for key,p in data['panels'].items():
        if key not in ('1','2','3','4','6') or not all(map(isfinite,p.values())) or not .8<=p['scale']<=1.2 or abs(p['bearing'])>.18:
            raise ValueError('Invalid panel calibration')
    x=data['panels']['3']
    if not 0<x['baseline']<min(x['start_range'],x['observed']/x['scale']):
        raise ValueError('Invalid launch calibration')
    return data

def normalize(obs,panels,h):
    if not obs or not panels or obs[0] not in panels['panels']:return obs
    key,u,v,age=obs
    if not all(map(isfinite,(u,v,age))) or u<=0:return obs
    p=panels['panels'][key]
    g,a=p['scale'],p['bearing']
    x,y=h['base_from_camera'][:2]
    if 'start_range' in p:
        # Distinguish the known-X intercept from the change per wheel metre.
        d=hypot(u,v)
        base=p['start_range']-p['baseline']
        measured=p['observed']-g*p['baseline']
        estimate=base+(d-measured)/g if d>measured else d*base/measured
        ref=max(base,estimate)
        a=atan2(p['start_range']*p['bearing_at_X']+a*(ref-p['start_range']),ref)
        g=d/estimate
    du,dv=(u-x)/g,(v-y)/g
    return key,x+du*cos(a)+dv*sin(a),y-du*sin(a)+dv*cos(a),age

