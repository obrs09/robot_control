"""Read-only geometric lag diagnosis from the recorded Stage 6B truth rays."""
import csv
import json
from pathlib import Path
import numpy as np


def main():
    path = Path(__file__).resolve().parents[2]/'stage_06b_illumination/artifacts/tests/20261106-6b-final/samples.csv'
    with path.open() as f:
        rows = list(csv.DictReader(f))
    selected = [r for r in rows if r['phase'] in ('navigation', 'injected') and r['hit_x']]
    rows, last_stamp = [], -1.
    for row in selected:
        stamp = float(row['truth_sim'])
        if stamp > last_stamp:
            rows.append(row)
            last_stamp = stamp
    def col(name): return np.array([float(r[name]) for r in rows])
    t = col('truth_sim')
    origin = np.column_stack([col('origin_'+k) for k in 'xyz'])
    hit = np.column_stack([col('hit_'+k) for k in 'xyz'])
    desired = np.column_stack([col('desired_'+k) for k in 'xyz'])
    a = hit-origin
    # light_frame is exactly +0.156 m along the lamp axis from its pivot.
    # Joint-rate lag should be fitted at that pivot, whereas the task's spot
    # error is naturally measured from the emitted ray origin.
    pivot = origin-.156*a/np.linalg.norm(a,axis=1)[:,None]
    v = desired-pivot
    desired_bearing = np.unwrap(np.arctan2(v[:,1],v[:,0]))
    actual_bearing = np.unwrap(np.arctan2(a[:,1],a[:,0]))
    desired_tilt = np.arctan2(v[:,2],np.linalg.norm(v[:,:2],axis=1))
    actual_tilt = np.arctan2(a[:,2],np.linalg.norm(a[:,:2],axis=1))
    error_pan = (desired_bearing-actual_bearing+np.pi)%(2*np.pi)-np.pi
    error_tilt = desired_tilt-actual_tilt
    # Commanded yaw rate is an approximation during acceleration; use steady
    # windows below, and never describe it as measured odometry velocity.
    yaw_rate = col('angular_rps')
    desired_rate = np.gradient(desired_bearing,t)-yaw_rate
    tilt_rate = np.gradient(desired_tilt,t)
    yaw_acc = np.gradient(yaw_rate,t)
    lag_fit = lambda e,rate,mask: {'count':int(mask.sum()),
        'lead_seconds':float(np.dot(e[mask],rate[mask])/np.dot(rate[mask],rate[mask])),
        'correlation':float(np.corrcoef(e[mask],rate[mask])[0,1]),
        'mean_abs_error_deg':float(np.mean(np.abs(e[mask]))*180/np.pi)} if mask.sum()>4 else {}
    steady = (np.abs(desired_rate)>.05)&(np.abs(yaw_acc)<.1)
    moving = np.abs(desired_rate)>.05
    lift = (col('lift_joint')>.02)&(col('lift_joint')<.23)&(np.abs(tilt_rate)>.001)
    print(json.dumps({'pan_all_motion':lag_fit(error_pan,desired_rate,moving),
        'pan_steady_velocity':lag_fit(error_pan,desired_rate,steady),
        'tilt_during_lift':lag_fit(error_tilt,tilt_rate,lift),
        'max_pan_error_deg':float(np.max(np.abs(error_pan))*180/np.pi),
        'max_tilt_error_deg':float(np.max(np.abs(error_tilt))*180/np.pi),
        'selected':[{k: rows[i][k] for k in ['truth_sim','orbit_state','angular_rps','linear_mps','lift_joint','beam_deg','spot_error_m']} | {
            'desired_pan_rate_approx':float(desired_rate[i]),'pan_error_deg':float(error_pan[i]*180/np.pi),
            'tilt_error_deg':float(error_tilt[i]*180/np.pi)} for i in np.argsort(np.abs(error_pan))[-5:]]},indent=2))


if __name__=='__main__': main()
