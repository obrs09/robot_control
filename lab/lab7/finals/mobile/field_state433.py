"""Offline data only. Restore V4.32 state before the decision under test.

Earlier recorded turns paused at 18 mm, so V4.33 may change commands before
the event. These checkpoints contain no later sensor samples or commands.
"""
import json, gzip
from field import ROOT
from navigation import Navigator

def unpack(d):
    from collections import deque
    from decisions424 import Field, Fusion, References, WheelTail, ClosingWall, PivotStream
    k=d.get('_type')
    if not k:return d
    if k=='deque':return deque(d['items'],maxlen=d['cap'])
    if k in ('tuple','dict','set'):return dict(tuple=tuple,dict=dict,set=set)[k](d['items'])
    cls={c.__name__:c for c in (Navigator,Field,Fusion,References,WheelTail,ClosingWall,PivotStream)}[k]
    obj=cls.__new__(cls)
    vars(obj).update(d['fields'])
    if cls is Navigator:
        obj.leg=obj.route['legs'][obj.i]
        obj.filter.field=obj.field
    return obj


def restore(name, samples):
    path=ROOT/'evidence/departure433'/(name+'.json.gz')
    seed=json.loads(gzip.decompress(path.read_bytes()),object_hook=unpack)
    n,start=seed['state'],seed['index']
    q=samples[start-1]
    assert n.time==q['control_s'] and n.state==q['state'] and n.i+1==q['leg']
    return n,q['cmd'],start
