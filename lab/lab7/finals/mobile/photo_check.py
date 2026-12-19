"""Test the photo map with independent physical walls, tag and pickup lines."""
import json
from field import ROOT,Field
from simulate import drive

def check(b,c):
    raw=json.loads((ROOT/'config/field.json').read_bytes())
    for i in (6,7,8,9):
        raw['boundary'][i][1]+=b
    for i in (2,3,4,5):
        raw['boundary'][i][1]+=c
    raw['tags']['3'][1]+=b
    legs=json.loads((ROOT/'config/route.json').read_bytes())['legs']
    docks={leg['dock']:[leg['to'][0],leg['to'][1]+{'B':b,'C':c}[leg['dock']]]
           for leg in legs if leg.get('dock') in ('B','C')}
    return drive(trial=True,survey=True,physical_field=Field(raw),physical_docks=docks)

if __name__=='__main__':
    cases=[]
    for b,c in [(0,0),(.01,.01),(-.01,-.01),(.01,-.01),(-.01,.01),(.02,0),(-.02,0),(0,.02),(0,-.02)]:
        d=check(b,c)
        print(b,c,d['result'],d['reason'],[round(q[0]*1000,1) for q in d['docks'].values()],flush=True)
        cases.append(dict(b_shift_m=b,c_shift_m=c,simulation=d))
    (ROOT/'reports/map_sensitivity412.json').write_text(json.dumps(cases,indent=2))
    raise SystemExit(int(any(row['simulation']['result']!='done' for row in cases)))
