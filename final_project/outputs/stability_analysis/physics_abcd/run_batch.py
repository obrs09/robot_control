"""Run A-D using the already-reviewed flexible beam transient solver.

The sequential CASE assignment only selects input parameters. Each saved trajectory
is independently integrated; trajectories are not constructed by scaling a run.
"""
from pathlib import Path
import sys
import csv
import json
import numpy as np

OUT=Path(__file__).resolve().parent
ROOT=OUT.parent
sys.path.insert(0,str(ROOT/'physics_pilot'))
import flexible_beam_pilot as solver

SOURCE=json.loads((ROOT/'results.json').read_text(encoding='utf-8'))
SPEEDS=[.05,.10,.15,.25]
HEADER='time_sec,base_x_m,base_speed_mps,base_acceleration_mps2,tip_relative_x_mm,tip_relative_angle_deg,tip_relative_velocity_mmps,tip_relative_angular_velocity_degps'

def compare(result,reference):
    return dict(peak_delta_relative_to_finest=result['peak_tip_displacement_mm']/reference['peak_tip_displacement_mm']-1,
        peak_angle_relative_to_finest=result['peak_tip_angle_deg']/reference['peak_tip_angle_deg']-1,
        frequency_relative_to_finest=result['first_frequency_hz']/reference['first_frequency_hz']-1)

def main():
    cases=[]
    for entry in SOURCE['results']:
        case=entry['case'];solver.CASE=dict(case)
        print('Running '+case['id'],flush=True)
        # Use the same sampling on all meshes to distinguish mesh and time effects.
        convergence=[]
        for ne,dt in [(8,.0005),(16,.0005),(32,.001),(32,.0005)]:
            value,_=solver.simulate(ne,dt,.25)
            value['case_id']=case['id']
            convergence.append(value)
        reference=convergence[-1]
        for value in convergence:value.update(compare(value,reference))
        maximum_mesh_delta=max(abs(convergence[i]['peak_delta_relative_to_finest']) for i in [0,1])
        maximum_mesh_angle=max(abs(convergence[i]['peak_angle_relative_to_finest']) for i in [0,1])
        maximum_mesh_frequency=max(abs(convergence[i]['frequency_relative_to_finest']) for i in [0,1])
        time_delta=abs(convergence[-2]['peak_delta_relative_to_finest'])
        time_angle=abs(convergence[-2]['peak_angle_relative_to_finest'])
        assert max(maximum_mesh_delta,maximum_mesh_angle,maximum_mesh_frequency)<.001, case['id']+' mesh convergence failure'
        assert max(time_delta,time_angle)<.001,case['id']+' sampling convergence failure'
        assert max(v['static_check']['delta_relative_error'] for v in convergence)<1e-7
        assert max(v['static_check']['theta_relative_error'] for v in convergence)<1e-7
        zero,zero_data=solver.simulate(32,.0005,0.)
        assert np.max(np.abs(zero_data[:,4:]))==0.,case['id']+' zero input failure'
        runs=[]
        for speed in SPEEDS:
            result,data=solver.simulate(32,.0005,speed)
            filename=f"{case['id']}_braking_{speed:.2f}mps.csv"
            np.savetxt(OUT/filename,data,delimiter=',',comments='',fmt='%.12g',header=HEADER)
            result.update(trajectory_file=filename,case_id=case['id'])
            # Verify measured peaks from the persisted samples, not just metadata.
            saved=np.loadtxt(OUT/filename,delimiter=',',skiprows=1)
            assert np.isclose(np.max(np.abs(saved[:,4])),result['peak_tip_displacement_mm'],rtol=1e-10)
            assert np.isclose(np.max(np.abs(saved[:,5])),result['peak_tip_angle_deg'],rtol=1e-10)
            runs.append(result)
        for run in runs:
            expected=run['speed_mps']/.25
            assert abs(run['peak_tip_displacement_mm']/runs[-1]['peak_tip_displacement_mm']-expected)<1e-8
            assert abs(run['peak_tip_angle_deg']/runs[-1]['peak_tip_angle_deg']-expected)<1e-8
        checks=dict(static_beam_solution=True,mesh_refinement_convergence=True,time_sampling_convergence=True,
                    zero_input_zero_increment=True,independent_run_linear_scaling=True,persisted_peak_matches=True)
        cases.append(dict(case=case,runs=runs,checks=checks,convergence=convergence,
            convergence_max_errors=dict(mesh_displacement=maximum_mesh_delta,mesh_angle=maximum_mesh_angle,
                mesh_frequency=maximum_mesh_frequency,time_displacement=time_delta,time_angle=time_angle),
            zero_input_reference=zero))
    old_d=json.loads((ROOT/'physics_pilot'/'pilot_results.json').read_text(encoding='utf-8'))
    current_d=next(c for c in cases if c['case']['id']=='D')
    max_d_error=0.
    for old,new in zip(old_d['runs'],current_d['runs']):
        for key in ['peak_tip_displacement_mm','peak_tip_angle_deg','first_frequency_hz']:
            max_d_error=max(max_d_error,abs(new[key]/old[key]-1))
    assert max_d_error<1e-10,'D regression differs from original pilot'
    current_d['checks']['matches_original_D_pilot']=True
    common=dict(SOURCE['common'])
    common.update(stiffness_scale=.5,modal_damping_ratio=.02,elements=32,dt_sec=.0005,duration_sec=8.,
        excitation='Straight uniform deceleration in 0.5 seconds, then stationary; no turn',
        gravity_geometric_stiffness=True)
    report=dict(common=common,method='Euler-Bernoulli finite-element transient dynamics, all modes integrated with exact constant-input transitions',
        scope='Flexible structure under prescribed base translation. No wheel-ground contact, base pitch/roll, road impact, joint backlash, or active stabilization.',
        envelope_interpretation='Peak 1-D displacement extended to unknown horizontal heading under isotropic equivalent circular-tube assumption; not a probability contour or a simulated circular trajectory.',
        source_parameters='../results.json',solver='../physics_pilot/flexible_beam_pilot.py',
        cases=cases,D_regression_max_relative_error=max_d_error)
    (OUT/'results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    fields=['case_id','speed_mps','acceleration_mps2','peak_tip_displacement_mm','peak_tip_angle_deg',
        'tip_displacement_peak_time_sec','tip_angle_peak_time_sec','first_frequency_hz',
        'static_gravity_displacement_mm','static_gravity_angle_deg','trajectory_file']
    with (OUT/'summary.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        for case in cases:
            for run in case['runs']:writer.writerow({k:run[k] for k in fields})
    print(json.dumps(dict(peak_at_025=[dict(case=c['case']['id'],displacement_mm=c['runs'][-1]['peak_tip_displacement_mm'],
        angle_deg=c['runs'][-1]['peak_tip_angle_deg'],frequency_hz=c['runs'][-1]['first_frequency_hz'],
        checks=c['checks'],convergence=c['convergence_max_errors']) for c in cases],D_match_error=max_d_error),indent=2),flush=True)

if __name__=='__main__':main()
