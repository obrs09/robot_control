"""Verify source rows, compare trajectories, and publish CSVs and camera recordings."""
import csv
import json
import os
import re
import tempfile
from pathlib import Path
import numpy as np
from lighting_evaluation.processes import atomic_json
from lighting_person_follow.walk import DURATION
from .people import PEOPLE, STAGE
from .recordings import render
from .scoring import METRICS, SETPOINT, frozen_inputs, read_rows, sha, summarize

FRAME_FIELDS=('time_s','stamp_ns','hit','valid','rgbd_reason','control_valid','distance_m','setpoint_m',
              'signed_distance_error_cm','distance_error_cm','range_bias_cm','height_error_cm','position_cm','lamp_deg')
SUMMARY_FIELDS=('participant','route','height_m','width_m','depth_m','mean_distance_m','signed_bias_cm',
                'distance_rms_cm','position_rms_cm','lamp_rms_deg','within_5cm_percent','frames','valid_rgbd_frames',
                'detector_hits','tracking_ready_frames','mean_rgbd_range_bias_cm','measured_route_difference_cm')


def verify_trial(out, person, case, inputs):
    result=json.loads((out/'result.json').read_text())
    rows=read_rows(out)
    if (not result['success'] or result['participant']!=person or result['case']!=case
            or result['frozen_inputs']!=inputs or not all(c['passed'] for c in result['checks'].values())
            or result['appearance']!=PEOPLE[person] or abs(result['duration_s']-DURATION[case])>1e-8):
        raise ValueError(f'Incomplete/incompatible run: {out}')
    again=summarize(rows)
    if any(result[k]!=v for k,v in again.items()) or any(r['case']!=case for r in rows):
        raise ValueError('Aggregates do not match the source record')
    # Independent recomputation from physical XYZ and measured lamp orientation.
    human=np.asarray([r['body_xy'] for r in rows])
    base=np.asarray([r['base_xy'] for r in rows])
    dist=np.linalg.norm(human-base,axis=1)
    axis=np.asarray([r['lamp_axis'] for r in rows])
    target=np.asarray([r['truth_xyz'] for r in rows])-np.asarray([r['lamp_origin'] for r in rows])
    cos=np.einsum('ij,ij->i',axis,target)/(np.linalg.norm(axis,axis=1)*np.linalg.norm(target,axis=1))
    angle=np.degrees(np.arccos(np.clip(cos,-1,1)))
    valid=[r for r in rows if r['valid']]
    if (not np.allclose(dist,[r['distance_m'] for r in rows],rtol=0,atol=1e-8)
            or not np.allclose(100*(dist-SETPOINT),[r['signed_distance_error_cm'] for r in rows])
            or not np.allclose(angle,[r['lamp_deg'] for r in rows],rtol=0,atol=1e-6)):
        raise ValueError('Disagreement with recorded ranges or lamp axes')
    if valid:
        delta=np.asarray([r['measured_xyz'] for r in valid])-np.asarray([r['truth_xyz'] for r in valid])
        if not np.allclose(100*np.linalg.norm(delta,axis=1),[r['position_cm'] for r in valid]):
            raise ValueError('Disagreement with scored 3D landmarks')
    stamps=np.array([r['stamp_ns'] for r in rows])
    if np.max(np.abs(np.diff(stamps)-100_000_000))>2_000_000:
        raise ValueError('Missing camera exposures')
    log=(out/'simulation.log').read_text(errors='replace').splitlines()
    exits=[]
    for i,line in enumerate(log):
        if 'process has died' not in line:
            continue
        match=re.search(r'\[(parameter_bridge-\d+)\]: process has died',line)
        if not (match and result.get('world_paused_for_shutdown')
                and any(previous.startswith('['+match[1]+']') and 'signal_handler(SIGINT/SIGTERM)' in previous
                        for previous in log[:i])):
            raise ValueError('Unexpected simulation process exit: '+line)
        exits.append(line)
    return dict(result=result,rows=rows,bridge_exit_logs=exits)


def route_difference(entries, case):
    anchor=entries.get('reference',next(iter(entries.values())))
    t=np.arange(.1,DURATION[case]-.1,.1)
    def ground_track(item):
        rows=item['rows']
        return np.column_stack([np.interp(t,[r['time_s'] for r in rows],[r['body_xy'][i] for r in rows])
                                for i in (0,1)])
    center=ground_track(anchor)
    return {p:float(100*np.linalg.norm(ground_track(e)-center,axis=1).max()) for p,e in entries.items()}


def write_table(path, fields, rows):
    with path.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fields,extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)


def publish(root, people, cases):
    root=Path(root)
    inputs=frozen_inputs()
    matrix={case:{p:verify_trial(root/p/case,p,case,inputs) for p in people} for case in cases}
    public=STAGE/'output' if set(people)==set(PEOPLE) and set(cases)==set(DURATION) else root/'exports'
    public.mkdir(exist_ok=True)
    summary=[]; frames=[]; details=[]
    manifest=dict(run=root.name,frozen_inputs=inputs,setpoint_m=SETPOINT,metrics=METRICS,participants={},gifs={})
    with tempfile.TemporaryDirectory(dir=public,prefix='.export-') as scratch:
        temp=Path(scratch)
        for case,entries in matrix.items():
            differences=route_difference(entries,case)
            if max(differences.values())>1.0:
                raise ValueError('Physical routes differed by more than 1 cm: '+str(differences))
            for person,e in entries.items():
                r=e['result']
                dimensions=r['standing_extents_m']
                row=dict(participant=person,route=case,height_m=dimensions['height'],width_m=dimensions['width'],
                         depth_m=dimensions['depth'],measured_route_difference_cm=differences[person],
                         distance_rms_cm=r['errors']['distance_error_cm']['rms'],position_rms_cm=r['errors']['position_cm']['rms'],
                         lamp_rms_deg=r['errors']['lamp_deg']['rms'])
                row.update({k:r[k] for k in SUMMARY_FIELDS if k in r})
                radial=[v['range_bias_cm'] for v in e['rows'] if v['valid']]
                row['mean_rgbd_range_bias_cm']=float(np.mean(radial)) if radial else None
                summary.append(row)
                frames.extend(dict(participant=person,route=case,**v) for v in e['rows'])
                for k in METRICS:
                    details.append(dict(participant=person,route=case,metric=k,**r['errors'][k]))
                manifest['participants'].setdefault(person,{})[case]=dict(**row,appearance=PEOPLE[person],checks=r['checks'],
                    reasons=r['invalid_reasons'],bridge_exit_logs=e['bridge_exit_logs'],
                    frames_sha256=sha(root/person/case/'frames.jsonl'))
                stem='08E_'+person+'_'+case
                manifest['gifs'][stem]=render(root,case,{person:e},temp,stem)
            if len(entries)>1:
                stem='08E_'+case+'_all'
                manifest['gifs'][stem]=render(root,case,entries,temp,stem)
            print('Verified camera recordings for',case,flush=True)
        write_table(temp/'comparison.csv',SUMMARY_FIELDS,summary)
        write_table(temp/'error_statistics.csv',('participant','route','metric','n','mean','rms','p95','peak'),details)
        write_table(temp/'frames.csv',('participant','route',*FRAME_FIELDS),frames)
        for path in temp.iterdir():
            os.replace(path,public/path.name)
        atomic_json(public/'comparison.json',manifest)
    print('Published',len(summary),'trials and',len(manifest['gifs']),'GIFs in',public,flush=True)
