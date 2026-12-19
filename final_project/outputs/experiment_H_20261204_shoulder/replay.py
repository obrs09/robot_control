from pathlib import Path
import sys, types, csv, math, json, statistics as stats
from collections import Counter

OUT = Path(__file__).resolve().parent
H = OUT.parent / 'experiment_H_20261204'
sys.path.insert(0, str(OUT.parents[1] / 'hardware' / 'console'))
# No serial device is opened during static replay.
sys.modules['serial'] = types.ModuleType('serial')
from person_follow import PersonFollow


def read_csv(name):
    with (H / name).open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def write_csv(name, rows):
    with (OUT / name).open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def snapshot(data, frame):
    # Assumed fixed pose, exactly as in the original experiment H replay.
    p = PersonFollow()
    p.pose = (0., 0., 0.)
    stamp = frame['stamp']
    now = stamp + frame['age']
    pose = data['initial'][0]
    p.base_history.append((stamp, p.pose))
    p.camera_history.append((stamp, tuple(pose)))
    camera = (now, dict(position=pose, ready=True, enabled=[True, True]))
    obs = dict(width=1152, height=648, capture=stamp, sequence=frame['seq'],
               people=frame['people'], fresh=True)
    return p.observe(camera, obs, dict(tracking_calibration=data['layout']),
                     data['tray'], now, 0, feet=True)


def replay():
    calibration = json.loads((H / 'calibration.json').read_text())
    groups = {k: json.loads((H / 'raw' / (k+'.json')).read_text())
              for k in ('test165', 'ref200', 'test235')}
    reference = groups['ref200']
    template = PersonFollow()
    template.pose = (0., 0., 0.)
    first = reference['rows'][:3]
    assert [r['seq'] for r in first] == calibration['frame_ids']
    for frame in first:
        template.sights.append(snapshot(reference, frame))
    template.problem = ''
    template.lock(calibration['reference_cm']/100, 3., 1,
                  dict(requested_wheels=[0, 0]), first[-1]['stamp']+first[-1]['age'])
    assert template.heights == (calibration['ankle_plane_m'], calibration['shoulder_plane_m'])
    archived = read_csv('frames.csv')
    old = {(r['station'], int(r['seq'])):r for r in archived}
    assert len(old) == len(archived) == 102
    rows = []
    for station, data in groups.items():
        assert data['initial'] == reference['initial'] and data['layout'] == reference['layout']
        assert data['tray'] == reference['tray'] and len(data['rows']) == 34
        for frame in data['rows']:
            prev = old.pop((station, frame['seq']))
            calib = station == 'ref200' and frame['seq'] in calibration['frame_ids']
            assert calib == (prev['status']=='calibration')
            if calib:
                continue
            p = PersonFollow()
            p.pose = template.pose
            p.heights = template.heights
            try:
                p.locate(snapshot(data, frame))
                dist = 100 * p.estimate
                status = 'valid'
            except ValueError as exc:
                dist, status = None, str(exc)
            truth = int(prev['truth_cm'])
            before = float(prev['estimated_cm']) if prev['estimated_cm'] else None
            rows.append(dict(station=station, seq=frame['seq'], truth_cm=truth,
                             old_cm=before, new_cm=dist, old_status=prev['status'], new_status=status,
                             old_error_cm=before-truth if before is not None else None,
                             new_error_cm=dist-truth if dist is not None else None))
    assert not old and len(rows)==99
    return rows


def summary(name, rows, version):
    errors = [r[version+'_error_cm'] for r in rows if r[version+'_cm'] is not None]
    n = len(errors)
    return dict(group=name, version=version, total=len(rows), accepted=n, rate_pct=100*n/len(rows),
                bias_cm=stats.mean(errors) if n else None,
                mae_cm=stats.mean(map(abs, errors)) if n else None,
                rmse_cm=math.sqrt(stats.mean(e*e for e in errors)) if n else None,
                within10cm=sum(abs(e)<=10 for e in errors),
                over10cm_too_far=sum(e>10 for e in errors),
                worst_overestimate_cm=max([0.]+errors) if n else None,
                worst_underestimate_cm=min([0.]+errors) if n else None)


if __name__ == '__main__':
    rows = replay()
    tests = [r for r in rows if r['station']!='ref200']
    common = [r for r in tests if r['old_cm'] is not None and r['new_cm'] is not None]
    added = [r for r in tests if r['old_cm'] is None and r['new_cm'] is not None]
    dropped = [r for r in tests if r['old_cm'] is not None and r['new_cm'] is None]
    print('test frames / common / added / lost', len(tests),len(common),len(added),len(dropped))
    results = []
    for name, batch in [('pooled',tests), ('paired',common), ('added',added), ('lost',dropped)] + [
            (k,[r for r in rows if r['station']==k]) for k in ('test165','test235','ref200')]:
        if not batch:
            continue
        for key in ('old','new'):
            result = summary(name,batch,key)
            results.append(result)
            print(name, key, ' '.join(f"{k}={v:.3f}" for k,v in list(result.items())[2:] if v is not None))
    print('Rejected',Counter(r['new_status'] for r in tests))
    if '--baseline' in sys.argv:
        assert all(r['old_status']==r['new_status'] and r['old_cm']==r['new_cm'] for r in rows)
        print('Original outputs reproduced exactly.')
    else:
        write_csv('paired_frames.csv', rows)
        write_csv('comparison.csv', results)

