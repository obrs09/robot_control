"""Offline timeline replay. Never imports, opens or drives a physical port."""
import csv
import json
import sys
from pathlib import Path
here=Path(__file__).resolve().parent
root=here.parents[1]
sys.path.insert(0,str(root/'hardware/console'))
import test_controls  # Use the workstation fixture for unavailable GPIO.
from manual_arc import ManualArc
layout=json.loads((root/'hardware/camera_live/gimbal-range.json').read_text())
with (here/'arc_all.csv').open(encoding="utf-8-sig") as f:
    samples=[r for r in csv.DictReader(f) if r['row_type']=='sample' and r['base_mode']=='arc']

def replay(hold):
    a=ManualArc()
    out=[]
    for r in samples:
        t=float(r['monotonic_s'])
        base=dict(online=r['base_online']=="1",odom_stamp=float(r['odom_stamp_s']),
                  odom_epoch=int(r['odom_epoch']),odom_mm=[int(r[k]) for k in ('odom_x_mm','odom_y_mm')],
                  heading_deg=float(r['heading_deg']),requested_wheels=[0,0],zero_pending=False)
        camera=(float(r['camera_sample_s']),dict(ready=True,enabled=[True,True],
                    position=[float(r[k]) for k in ('camera_pan_cmd_deg','camera_tilt_cmd_deg')]))
        obs={}
        if r['frame_seq']:
            people=[]
            if r['selected_score']:
                people.append(dict(score=float(r['selected_score']),
                    box=[float(r['box_'+k+'_px']) for k in ('left','top','right','bottom')]))
            obs=dict(fresh=True,sequence=int(r['frame_seq']),capture=float(r['capture_s']),target='person',
                     width=int(r['image_w_px']),height=int(r['image_h_px']),people=people,
                     person_percent=int(r['person_percent']),arc_box_check=r['arc_box_check'])
        a.update(base,camera,obs,layout,0.,t,0.)
        if r['arc_radius_m'] and a.center is None:
            a.lock(float(r['arc_radius_m']),10,base,t)
            if hold:
                # Counterfactual only. No real nonzero wheel request occurred.
                a.hold,a.direction,a.speed=11,'ccw',25
        if a.center is not None:
            a.deadline=t+.52
            left=a.motion_until-t
            out.append([hold,r['trial_s'],r['frame_seq'],r['selected_score'],int(a.miss is not None),
                        round(max(0,left)*1000,2),a.problem])
            if a.problem:break
    return out
idle=replay(False)
active=replay(True)
print(idle,active,sep='\n')
assert not any(r[4] for r in idle)
assert idle[-1][2]=='3478' and idle[-1][-1]
assert any(r[2]=='3478' and r[4] for r in active)
assert "0.5" in active[-1][-1]
with (here/'hold_replay.csv').open('w',encoding="utf-8-sig",newline='') as f:
    w=csv.writer(f)
    w.writerow("simulated_press trial_s frame_seq score using_last time_left_ms reason".split())
    w.writerows(idle+active)
