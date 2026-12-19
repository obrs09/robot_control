"""Offline suffix checks, using each held-out response without generating new measurements."""
import json
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from field import ROOT
from empirical import drive,model

def one(q):
    i,mode,station,cm=q
    d=drive(i,mode=mode,from_station=station,back_cm=cm,trace=True)
    assert d['profile'] is None
    return d

if __name__=='__main__':
    profiles=[i for i,p in enumerate(model()['profiles']) if p['part']=='test']
    tasks=[(i,m,k,cm) for m in ('survey','trial') for k,cm in [('A',0),('B',0),('C',0),('A',8)] for i in profiles]
    with ProcessPoolExecutor(6) as pool:rows=list(pool.map(one,tasks))
    (ROOT/'reports/starts435.json').write_text(json.dumps(rows,indent=1))
    print(Counter((q[1:],d['result']) for q,d in zip(tasks,rows)))
    for q,d in zip(tasks,rows):
        if d['result']!='done':print(q,d['result'],d['reason'],d['leg'],d['docks'])
    assert all(d['result']=='done' for d in rows)

