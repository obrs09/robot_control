"""Extra cases from this review, separate from the original development set."""
import json
import tempfile
from pathlib import Path
from simulate import drive

def main():
    reports=Path(__file__).parent/'reports'
    with tempfile.TemporaryDirectory() as temp:
        trace=Path(temp)/'audit.jsonl'
        rows={}
        for seed in range(9,21):
            d=drive(seed,'stress',trial=True,trace=trace)
            details=[]
            with trace.open(encoding='utf8') as stream:
                for line in stream:
                    frame=json.loads(line)
                    if not frame['events'] or frame['leg'] not in (3,4): continue
                    if frame['state'] not in ('drive','settle','square','dwell'): continue
                    details.append(dict(t=frame['t'],leg=frame['leg'],state=frame['state'],
                                        truth=frame['truth'],estimate=frame['pose']))
            d['approach_A']=details
            rows[str(seed)]=d
            print(seed,d['result'],d['reason'],d['docks'].get('A'),flush=True)
    (reports/'extra43.json').write_text(json.dumps(rows,indent=2),encoding='utf8')
    failures=[k for k,r in rows.items() if r['result']!='done' or not r['stationary'] or r['contact']
              or len(r['docks'])!=3 or any(d>.018 or a>4 for d,a in r['docks'].values())]
    print('Unresolved:',failures)
    return int(bool(failures))

if __name__=='__main__':
    raise SystemExit(main())
