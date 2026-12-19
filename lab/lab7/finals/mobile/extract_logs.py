"""Extract only the inputs for system identification. No controller poses as truth."""
import hashlib,gzip,json,sys
from pathlib import Path
from field import ROOT

FIELDS='time leg state cmd odom ir flags tag xyz odom_stamp ir_stamp odom_rx touch'.split()

def extract(paths):
    target=ROOT/'recordings'
    target.mkdir(exist_ok=True)
    runs={}
    for p in paths:
        run=p.stem if p.name!='robot.jsonl' else p.parent.name
        sha=hashlib.sha256(p.read_bytes()).hexdigest()
        if any(info['sha256']==sha for info in runs.values()):continue
        if run in runs:raise ValueError('Conflicting recording '+run)
        events=[json.loads(line) for line in p.read_bytes().splitlines() if line.strip()]
        samples=[x for x in events if x['event']=='sample']
        end=next((e for e in events if e['event'] in ('end','exception')),{})
        info=runs[run]=dict(sha256=sha,samples=len(samples),mode=events[0].get('mode'),
                      last_leg=end.get('leg'),reason=end.get('reason',end.get('detail')))
        if not samples:continue
        info['timestamped']='odom_rx_s' in samples[0]
        start=samples[0]['elapsed']
        with gzip.open(target/(run+'.gz'),'wt',encoding='utf8') as out:
            for r in samples:
                row=[r.get('control_s',r['elapsed']-start),r['leg'],r['state'],r['cmd'],r['odom'],
                     r['ir'],r['flags'],r.get('tag'),r.get('camera_xyz'),r.get('odom_stamp_ns'),
                     r.get('ir_stamp'),r.get('odom_rx_s'),r.get('touch')]
                out.write(json.dumps(row,separators=(',',':'))+'\n')
    (target/'manifest.json').write_text(json.dumps(dict(fields=FIELDS,runs=runs),indent=2),encoding='utf8')
    print(len(runs),sum(i['samples'] for i in runs.values()),sum(bool(i.get('timestamped')) for i in runs.values()))
if __name__=='__main__':
    paths=[]
    for name in sys.argv[1:]:
        p=Path(name)
        paths+=sorted(p.rglob('*.jsonl')) if p.is_dir() else [p]
    if not paths:raise SystemExit('Pass original run directories, or use the supplied recordings directly.')
    extract(paths)
