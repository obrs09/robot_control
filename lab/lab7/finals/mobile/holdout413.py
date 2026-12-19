"""Independent stress seeds reserved until the final controller was selected."""
import json
from concurrent.futures import ProcessPoolExecutor
from field import ROOT
from simulate import drive

def case(seed):
    return drive(seed,'stress',trial=True)

def passes(row):
    return (row['result']=='done' and row['leg']==14 and row['stationary']
            and not row['contact'] and row['min_gap']>0 and list(row['docks'])==['A','B','C']
            and all(d<=.018 and a<=4 for d,a in row['docks'].values()))

if __name__=='__main__':
    with ProcessPoolExecutor(max_workers=3) as pool:
        rows={str(r['seed']):r for r in pool.map(case,range(101,121))}
    (ROOT/'reports/holdout413.json').write_text(json.dumps(rows,indent=2),encoding='utf8')
    bad=[(k,r['result'],r['leg'],r['reason'],r['docks']) for k,r in rows.items() if not passes(r)]
    print(len(rows)-len(bad),'/',len(rows),'Unresolved:',bad)
    raise SystemExit(int(bool(bad)))
