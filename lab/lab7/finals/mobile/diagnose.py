"""Offline summary for a Pi JSONL or a simulate.py trace, including an SVG trajectory."""
import json
from collections import Counter
from pathlib import Path
import sys
from field import read,resolve_start


def report(source):
    source=Path(source)
    samples=[]
    events=[]
    for line in source.read_text(encoding='utf8').splitlines():
        try:
            row=json.loads(line)
        except json.JSONDecodeError:
            continue
        if 'cmd' in row:
            samples.append(row)
            events.extend(row.get('events',[]))
        elif row.get('event') not in ('sample',):
            events.append(row)
    summary=dict(samples=len(samples),events=events)
    if samples:
        sim='truth' in samples[0]
        summary.update(source='simulation' if sim else 'runtime_estimate',
                       modes=Counter(s['mode'] for s in samples),last_pose=samples[-1]['pose'],
                       ir_peaks=[max(c) for c in zip(*(s.get('ir',s.get('raw')) for s in samples))],
                       vision=Counter(s.get('vision','unavailable') for s in samples),
                       max_ages=[max(c) for c in zip(*(s.get('ages',[]) for s in samples))])
        draw(source.with_suffix('.svg'),samples,sim)
    source.with_suffix('.summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),
                                                  encoding='utf8')


def draw(path,rows,sim):
    def config(name):
        p=path.parent/'config'/(name+'.json')
        return json.loads(p.read_text(encoding='utf8')) if p.exists() else read(name)
    f,r=config('field'),config('route')
    def xy(x,y,*_):
        return round(552+x*151,2),round(562-y*151,2)
    def points(seq):
        return ' '.join('%s,%s'%xy(*p) for p in seq)
    lines=['<svg xmlns="http://www.w3.org/2000/svg" width="792" height="770" viewBox="0 0 792 770">',
           '<rect width="100%" height="100%" fill="#f3f6f8"/>',
           '<g font-family="Arial,sans-serif" fill="#12314b">',
           '<text x="32" y="34" font-size="20" font-weight="bold">LAB 7   /   '+
           ('Closed-loop simulation' if sim else 'Robot estimate')+'</text>',
           f'<polygon points="{points(f["boundary"])}" fill="#fff" stroke="#29465e" stroke-width="8"/>',
           f'<polyline points="{points(f["finish_line"])}" stroke="#d4a64c" stroke-width="6"/>']
    for key,color,width in [('pose','#e88125',3.8),('truth','#007d79',2.1)]:
        if key not in rows[0]:
            continue
        seq=[s[key] for s in rows[::2]]+[rows[-1][key]]
        lines.append(f'<polyline points="{points(seq)}" fill="none" stroke="{color}" stroke-width="{width}"/>')
    for k,v in f['tags'].items():
        x,y=xy(*v)
        lines.append(f'<circle cx="{x}" cy="{y}" r="10" fill="#29465e"/>')
        lines.append(f'<text x="{x}" y="{y+4}" text-anchor="middle" font-size="12" fill="white">{int(k)}</text>')
    for leg in r['legs']:
        if 'dock' in leg:
            x,y=xy(*leg['to'])
            lines.append(f'<circle cx="{x}" cy="{y}" r="11" fill="#007d79"/>')
            lines.append(f'<text x="{x}" y="{y+5}" text-anchor="middle" font-size="14" fill="white">{leg["dock"]}</text>')
    x,y=xy(*resolve_start(r))
    lines.append(f'<text x="{x-20}" y="{y+8}" font-weight="bold">X</text>')
    lines.extend(['<text x="32" y="731" font-size="15" fill="#ac5610">Orange   Estimated pose</text>',
                  '<text x="263" y="731" font-size="15" fill="#007d79">'+
                  ('Teal   Simulated truth' if sim else 'No ground truth')+'</text>',
                  '<text x="521" y="731" font-size="15">1–6   Wall tags</text>','</g></svg>'])
    path.write_text('\n'.join(lines),encoding='utf8')


if __name__=='__main__':
    report(sys.argv[1])
