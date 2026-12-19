"""Offline inventory of explicit stop sites and regression metrics. No network."""
import ast
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parent
def inventory():
    rows=[]
    for name in ('run','robot','recovery','safety','navigation','junction','learned','straight','field','visual','survey'):
        path=ROOT/(name+'.py')
        src=path.read_text(encoding='utf8')
        tree=ast.parse(src)
        for node in ast.walk(tree):
            kind=''
            if isinstance(node,ast.Call):
                fn=getattr(node.func,'attr',getattr(node.func,'id',''))
                if fn in ('stop','halt','reject','terminate','kill','exit'):kind=fn
            if isinstance(node,ast.Raise):kind='raise'
            if isinstance(node,ast.Return):
                if isinstance(node.value,ast.Constant) and isinstance(node.value.value,str) and node.value.value:
                    kind='reason'
                if getattr(node.value,'id',None)=='ZERO':kind='zero command'
            if kind:
                loc=[f for f in ast.walk(tree) if isinstance(f,ast.FunctionDef)
                     and f.lineno<=node.lineno<=f.end_lineno]
                rows.append(dict(file=path.name,line=node.lineno,function=loc[-1].name if loc else 'module',
                                 kind=kind,source=ast.get_source_segment(src,node)))
    return sorted(rows,key=lambda r:(r['file'],r['line']))

def verify():
    reports=ROOT/'reports'
    sites=inventory()
    (reports/'stop_inventory.json').write_text(json.dumps(sites,indent=2),encoding='utf8')
    rows=json.loads((reports/'closed_loop.json').read_bytes())
    stops={'race_conflict','race_blind','race_blocked','race_pinch','tag4_0.3'}
    assert len(rows)==35 and stops<=rows.keys()
    errors=[]
    for label,r in rows.items():
        assert r['stationary'] and not r['contact'] and r['min_gap']>0,label
        if label in stops:
            assert r['result']=='fault' and r['reason'],label
            continue
        assert r['result']=='done' and r['leg']==14 and set(r['docks'])==set('ABC'),label
        for dist,yaw in r['docks'].values():
            assert 0<=dist<=.018 and 0<=yaw<=4,label
            errors.append((dist,yaw))
    assert len(errors)==90
    strong=json.loads((reports/'strong_geometry.json').read_bytes())
    assert len(strong)==96 and all(x['success'] and x['gap']>0 for x in strong)
    replay=json.loads((reports/'strong_commands.json').read_bytes())
    assert replay['side_control']==replay['drive_frames']==470
    assert replay['old_zero']==64 and replay['new_zero']==0
    blue=json.loads((reports/'blue_geometry.json').read_bytes())
    assert len(blue)==144 and all(x['success'] and x['gap']>0 for x in blue)
    assert any(r['flag_frames'] for r in blue)
    lane=json.loads((reports/'lane_geometry.json').read_bytes())
    assert len(lane)==72 and all(x['success'] and x['gap']>0 for x in lane)
    print('30 completed, 5 stopped safely, 90 docks, maxima',max(x for x,y in errors),max(y for x,y in errors))
    print('72 lane cases, max cross',max(x['peak_cross'] for x in lane))
    print('Static sites (including planned braking and rejected candidates)',len(sites))

if __name__=='__main__':
    verify()
