"""Offline-only V4.5 state snapshots taken immediately before named log samples.
The new code executes the sample itself. No previous implementation is imported.
"""
from collections import deque
import json
from field import ROOT,Field
from navigation import Navigator
from visual import Fusion
from references import References

def decode(d):
    kind=d.get('_kind')
    if not kind:return d
    if kind=='deque':return deque(d['data'],maxlen=d['maxlen'])
    cls={'Navigator':Navigator,'Field':Field,'Fusion':Fusion}[kind]
    obj=cls.__new__(cls)
    vars(obj).update(d['data'])
    if cls is Navigator:
        from tail import WheelTail
        obj.tail=WheelTail()
        obj.refs=References()
        obj.corner_origin=None
        obj.join_plan=obj.retry=obj.view_run=None
        obj.panels=None
        obj.search_sign=0
        obj.events=[]
        obj.side_peak=getattr(obj,'side_peak',None)
        obj.rolling_pass=None
        obj.leg=obj.route['legs'][obj.i]
        obj.filter.field=obj.field
    return obj

def load(name):
    return json.loads((ROOT/'evidence'/'seeds46'/(name+'.json')).read_bytes(),object_hook=decode)

def step(n,x):
    return n.tick(x['control_s'],x['odom'],x['ir'],x['flags'],False,x.get('tag'),
                  ir_stamp=x['ir_stamp'],touch=x.get('touch'))

def branch(name):
    n,x,history=load(name)
    return n,step(n,x),x,history

