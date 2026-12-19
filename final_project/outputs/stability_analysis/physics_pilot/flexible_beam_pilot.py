"""D-case finite-element transient structural dynamics pilot.

Numerically assembles mass and stiffness from beam elements; the dynamic response
is integrated in all mass-normalized modes with exact constant-input transitions.
This is NOT a wheel/ground-contact or Gazebo full-robot simulation.
"""
from pathlib import Path
import csv
import json
import math
import numpy as np
from scipy.linalg import eigh, solve

OUT=Path(__file__).resolve().parent
SOURCE=OUT.parent/'results.json'
source=json.loads(SOURCE.read_text(encoding='utf-8'))
COMMON=source['common']
CASE=next(item['case'] for item in source['results'] if item['case']['id']=='D')
ETA=.5
ZETA=.02

def assemble(elements, gravity=True):
    L=CASE['length'];D=CASE['diameter'];t=CASE['wall'];rho=COMMON['density']
    A=math.pi*(D**2-(D-2*t)**2)/4
    I=math.pi*(D**4-(D-2*t)**4)/64
    EI=COMMON['elastic_modulus']*ETA*I
    mr=rho*A*L
    mt=CASE['lamp_mass']+CASE['gimbal_mass']+COMMON['camera_mass']
    # Effective rigid head rotational inertia about the beam tip bending axis.
    J=CASE['lamp_mass']*(CASE['lamp_dims'][0]**2+CASE['lamp_dims'][2]**2)/12
    J+=CASE['lamp_mass']*COMMON['lamp_eccentricity']**2
    J+=COMMON['camera_mass']*COMMON['camera_eccentricity']**2
    J+=CASE['gimbal_mass']*.05**2/2
    n=2*(elements+1);le=L/elements
    M=np.zeros((n,n));K=np.zeros((n,n));Kg=np.zeros((n,n))
    ke=EI/le**3*np.array([[12,6*le,-12,6*le],
       [6*le,4*le**2,-6*le,2*le**2],[-12,-6*le,12,-6*le],
       [6*le,2*le**2,-6*le,4*le**2]],float)
    me=rho*A*le/420*np.array([[156,22*le,54,-13*le],
       [22*le,4*le**2,13*le,-3*le**2],[54,13*le,156,-22*le],
       [-13*le,-3*le**2,-22*le,4*le**2]],float)
    gauss_x,gauss_w=np.polynomial.legendre.leggauss(4)
    for element in range(elements):
        ids=np.arange(2*element,2*element+4)
        M[np.ix_(ids,ids)]+=me;K[np.ix_(ids,ids)]+=ke
        if gravity:
            for gx,gw in zip(gauss_x,gauss_w):
                xi=(gx+1)/2;z=(element+xi)*le
                derivative=np.array([(-6*xi+6*xi**2)/le,1-4*xi+3*xi**2,
                                     (6*xi-6*xi**2)/le,-2*xi+3*xi**2])
                P=COMMON['gravity']*(mt+rho*A*(L-z))
                Kg[np.ix_(ids,ids)]+=P*np.outer(derivative,derivative)*le*gw/2
    M[-2,-2]+=mt;M[-1,-1]+=J
    rigid_translation=np.zeros(n);rigid_translation[::2]=1.
    # Full mass coupling includes the constrained-node part of consistent mass.
    force_per_base_accel=-(M@rigid_translation)[2:]
    Mred=M[2:,2:];Kred=(K-Kg)[2:,2:]
    vals,phi=eigh(Kred,Mred)
    if vals[0]<=0:raise ValueError('Loss of positive tangent stiffness: buckling instability')
    omega=np.sqrt(vals)
    gamma=phi.T@force_per_base_accel
    expected_delta=L**3/EI*(mt/3+mr/8)
    expected_theta=L**2/EI*(mt/2+mr/6)
    static=solve(K[2:,2:],force_per_base_accel,assume_a='pos')
    static_check=dict(delta_m=abs(float(static[-2])),theta_rad=abs(float(static[-1])),
      expected_delta_m=expected_delta,expected_theta_rad=expected_theta,
      delta_relative_error=abs(abs(static[-2])/expected_delta-1),
      theta_relative_error=abs(abs(static[-1])/expected_theta-1))
    gravity_moment=COMMON['gravity']*(CASE['lamp_mass']*COMMON['lamp_eccentricity']+
                                    COMMON['camera_mass']*COMMON['camera_eccentricity'])
    f_bias=np.zeros(len(Kred));f_bias[-1]=gravity_moment
    bias=solve(Kred,f_bias,assume_a='pos')
    return dict(M=Mred,K=Kred,phi=phi,omega=omega,gamma=gamma,
                static_check=static_check,beam_mass_kg=mr,head_mass_kg=mt,
                head_rotational_inertia_kgm2=J,EI=EI,
                gravity_static_tip_m=float(bias[-2]),gravity_static_theta_rad=float(bias[-1]))

def simulate(elements,dt,speed,gravity=True,duration=8.):
    model=assemble(elements,gravity)
    omega=model['omega'];phi=model['phi'];gamma=model['gamma']
    wd=omega*math.sqrt(1-ZETA*ZETA)
    decay=np.exp(-ZETA*omega*dt);sn=np.sin(wd*dt);cs=np.cos(wd*dt)
    E11=decay*(cs+ZETA*omega/wd*sn)
    E12=decay*sn/wd;E21=-omega**2*E12
    E22=decay*(cs-ZETA*omega/wd*sn)
    times=np.arange(round(duration/dt)+1)*dt
    q=np.zeros_like(omega);dq=np.zeros_like(omega)
    tip=np.zeros((len(times),4))
    stop=COMMON['stop_time']
    for index in range(len(times)-1):
        accel=-speed/stop if index*dt<stop-1e-12 else 0.
        equilibrium=gamma*accel/omega**2
        qnext=E11*q+E12*dq+(1-E11)*equilibrium
        dqnext=E21*q+E22*dq-E21*equilibrium
        q,dq=qnext,dqnext
        tip[index+1,:2]=phi[-2:,:]@q
        tip[index+1,2:]=phi[-2:,:]@dq
    motion_t=np.minimum(times,stop)
    base_x=speed*motion_t-.5*speed/stop*motion_t**2
    base_v=np.maximum(0,speed*(1-times/stop))
    base_a=np.where(times<stop-1e-12,-speed/stop,0.)
    peak_i=int(np.argmax(np.abs(tip[:,0])))
    peak_j=int(np.argmax(np.abs(tip[:,1])))
    result=dict(speed_mps=speed,stop_sec=stop,acceleration_mps2=speed/stop,
       elements=elements,free_dofs=2*elements,dt_sec=dt,duration_sec=duration,
       gravity_geometric_stiffness=gravity,
       first_frequency_hz=float(model['omega'][0]/(2*math.pi)),
       first_six_frequencies_hz=(model['omega'][:6]/(2*math.pi)).tolist(),
       peak_tip_displacement_mm=float(abs(tip[peak_i,0])*1000),
       tip_displacement_peak_time_sec=float(times[peak_i]),
       peak_tip_angle_deg=float(math.degrees(abs(tip[peak_j,1]))),
       tip_angle_peak_time_sec=float(times[peak_j]),
       final_tip_displacement_mm=float(tip[-1,0]*1000),
       static_gravity_displacement_mm=model['gravity_static_tip_m']*1000,
       static_gravity_angle_deg=math.degrees(model['gravity_static_theta_rad']),
       static_check=model['static_check'])
    result['camera_image_displacement_bound_px']=float(np.max(COMMON['focal_px']*(np.abs(tip[:,1])+np.abs(tip[:,0])/COMMON['target_distance'])))
    result['target_plane_displacement_bound_mm']=float(np.max((np.abs(tip[:,0])+COMMON['target_distance']*np.abs(tip[:,1]))*1000))
    data=np.column_stack([times,base_x,base_v,base_a,tip[:,0]*1000,np.degrees(tip[:,1]),tip[:,2]*1000,np.degrees(tip[:,3])])
    return result,data

def main():
    convergence=[]
    for n,dt in [(8,.001),(16,.001),(32,.001),(32,.0005)]:
        result,_=simulate(n,dt,.25)
        convergence.append(result)
    reference=convergence[-1]
    for result in convergence:
        result['peak_delta_relative_to_finest']=result['peak_tip_displacement_mm']/reference['peak_tip_displacement_mm']-1
        result['peak_angle_relative_to_finest']=result['peak_tip_angle_deg']/reference['peak_tip_angle_deg']-1
        result['frequency_relative_to_finest']=result['first_frequency_hz']/reference['first_frequency_hz']-1
    assert max(row['static_check']['delta_relative_error'] for row in convergence)<1e-7
    assert max(row['static_check']['theta_relative_error'] for row in convergence)<1e-7
    assert max(abs(row['peak_delta_relative_to_finest']) for row in convergence)<.001
    assert max(abs(row['peak_angle_relative_to_finest']) for row in convergence)<.001
    assert max(abs(row['frequency_relative_to_finest']) for row in convergence)<.001
    assert abs(convergence[-2]['peak_delta_relative_to_finest'])<.001
    assert abs(convergence[-2]['peak_angle_relative_to_finest'])<.001
    zero_speed,zero_data=simulate(32,.0005,0.)
    assert np.max(np.abs(zero_data[:,4:]))==0.
    runs=[]
    for speed in [.05,.10,.15,.25]:
        result,data=simulate(32,.0005,speed)
        filename=f"D_braking_{speed:.2f}mps.csv"
        np.savetxt(OUT/filename,data,delimiter=',',comments='',fmt='%.12g',
                   header='time_sec,base_x_m,base_speed_mps,base_acceleration_mps2,tip_relative_x_mm,tip_relative_angle_deg,tip_relative_velocity_mmps,tip_relative_angular_velocity_degps')
        result['trajectory_file']=filename
        runs.append(result)
    zero_g,_=simulate(32,.0005,.25,gravity=False)
    for run in runs:
        assert abs(run['peak_tip_displacement_mm']/runs[-1]['peak_tip_displacement_mm']-run['speed_mps']/.25)<1e-8
    report=dict(case='D',method='Euler-Bernoulli finite-element transient simulation; all modes integrated with exact zero-order-hold transitions',
      scope='Flexible structural response under prescribed base translation only; not Gazebo, contact, wheel lift, or whole-robot overturn simulation.',
      assumptions=dict(beam='Uniform circular tube, 32 elements, 64 free displacement/rotation DOFs',
        stiffness_scale=ETA,modal_damping_ratio=ZETA,tip_mass='Lamp + gimbal + camera at beam tip',
        tip_rotational_inertia='Head dimensions and horizontal offsets included; consistent with earlier reference model',
        gravity='Tip weight plus distributed beam self-weight geometric stiffness, subtracted from elastic stiffness; linearized about gravity-deflected equilibrium',
        excitation='Straight constant-deceleration stop from specified speed in 0.5 s, then zero base acceleration; no turn',
        initial_state='Zero incremental displacement and velocity about static equilibrium',
        excluded=['wheel-ground contact','base pitch or roll','road bumps','joint backlash','active stabilization','nonlinear large deformation'],
        material_parameters='Assumed design values, not measured or calibrated'),
      inputs=dict(common=COMMON,case=CASE),runs=runs,convergence=convergence,
      no_geometric_gravity_reference=zero_g,
      checks=dict(static_beam_solution=True,mesh_refinement_convergence=True,
                  time_sampling_convergence=True,linear_speed_scaling=True,
                  zero_speed_zero_increment=True),
      zero_speed_reference=zero_speed)
    (OUT/'pilot_results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(dict(runs=[{k:r[k] for k in ['speed_mps','peak_tip_displacement_mm','peak_tip_angle_deg','first_frequency_hz']} for r in runs],
                         checks=report['checks'],convergence=[{k:r[k] for k in ['elements','dt_sec','peak_delta_relative_to_finest','peak_angle_relative_to_finest']} for r in convergence]),indent=2))

if __name__=='__main__':main()
