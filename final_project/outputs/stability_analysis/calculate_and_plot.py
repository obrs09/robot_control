"""Selected design scenarios; idealized calculations, NOT hardware qualification.

All outputs are incremental elastic vibration about gravity-deflected equilibrium.
Maximum acceleration is a horizontal resultant, not just a longitudinal command.
"""
from pathlib import Path
import csv
import json
import math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties, fontManager

OUT = Path(__file__).resolve().parent
font_path = Path('/mnt/c/Windows/Fonts/msyh.ttc')
if font_path.exists():
    fontManager.addfont(str(font_path))
    plt.rcParams['font.family'] = FontProperties(fname=str(font_path)).get_name()
plt.rcParams.update({'font.size': 12, 'axes.titlesize': 14, 'axes.labelsize': 12,
                     'axes.unicode_minus': False, 'axes.spines.top': False,
                     'axes.spines.right': False, 'figure.facecolor': 'white',
                     'axes.facecolor': 'white', 'savefig.facecolor': 'white'})

COMMON = dict(base_mass=13.75, base_com_z=.206473, support_radius=.1464827,
              mount_height=.30, camera_mass=.03, lamp_eccentricity=.05,
              camera_eccentricity=.10, elastic_modulus=69e9, density=2700.,
              friction=.5, target_factor=2., dynamic_angle_deg=.1,
              stop_time=.5, turn_radius=2., test_speed=.25, target_distance=2.,
              focal_px=552.47, existing_speed_cap=.25, existing_accel_cap=.8,
              rigidity_range=[.5,1.], damping_range=[.02,.05], gravity=9.81)

CASES = [
 dict(id='A', name='轻灯＋短粗杆', length=1.10, diameter=.040, wall=.0015,
      lamp_mass=.30, gimbal_mass=.25, lamp_dims=[.18,.24,.14],
      proposed_speed=.25, proposed_accel=.8),
 dict(id='B', name='便携灯＋短粗杆', length=1.10, diameter=.040, wall=.0015,
      lamp_mass=.65, gimbal_mass=.50, lamp_dims=[.115,.085,.085],
      proposed_speed=.25, proposed_accel=.8),
 dict(id='C', name='较重灯＋短粗杆', length=1.10, diameter=.040, wall=.0015,
      lamp_mass=1.42, gimbal_mass=.70, lamp_dims=[.207,.115,.115],
      proposed_speed=.25, proposed_accel=.70),
 dict(id='D', name='较重灯＋高细杆', length=1.80, diameter=.030, wall=.0015,
      lamp_mass=1.42, gimbal_mass=.70, lamp_dims=[.207,.115,.115],
      proposed_speed=.05, proposed_accel=.10),
]

def model(case, eta, zeta):
    p=COMMON; g=p['gravity']; L=case['length']; D=case['diameter']; wall=case['wall']
    mp=p['density']*math.pi/4*(D**2-(D-2*wall)**2)*L
    mt=case['lamp_mass']+case['gimbal_mass']+p['camera_mass']
    M=p['base_mass']+mp+mt; H=p['mount_height']+L
    h=(p['base_mass']*p['base_com_z']+mp*(p['mount_height']+L/2)+mt*H)/M
    e=(case['lamp_mass']*p['lamp_eccentricity']+p['camera_mass']*p['camera_eccentricity'])/M
    I=math.pi/64*(D**4-(D-2*wall)**4); EI=p['elastic_modulus']*I*eta
    delta_per_a=L**3/EI*(mt/3+mp/8)
    theta_per_a=L**2/EI*(mt/2+mp/6)
    peak=1+math.exp(-math.pi*zeta/math.sqrt(1-zeta*zeta))
    J=case['lamp_mass']*(case['lamp_dims'][0]**2+case['lamp_dims'][2]**2)/12
    J+=case['lamp_mass']*p['lamp_eccentricity']**2+p['camera_mass']*p['camera_eccentricity']**2
    J+=case['gimbal_mass']*.05**2/2
    meff=mt+33/140*mp+J*(1.5/L)**2
    omega=math.sqrt(3*EI/L**3/meff)
    a_tip=g*(p['support_radius']-e)/h
    a_stability=a_tip/p['target_factor']
    a_sway=math.radians(p['dynamic_angle_deg'])/(peak*theta_per_a)
    a_grip=p['friction']*g
    a_max=min(a_stability,a_sway,a_grip)
    c=1/p['stop_time']**2; d=1/p['turn_radius']**2
    v_max=math.sqrt(2*a_max*a_max/(c+math.sqrt(c*c+4*d*a_max*a_max)))
    a_test=math.hypot(p['test_speed']/p['stop_time'],p['test_speed']**2/p['turn_radius'])
    moment=g*M*e
    return dict(pole_mass=mp,total_mass=M,com_height=h,eccentricity=e,EI=EI,
                delta_per_a=delta_per_a,theta_per_a=theta_per_a,peak_factor=peak,
                omega=omega,frequency_hz=omega/2/math.pi,
                settle_sec=4/(zeta*omega),static_delta_m=moment*L*L/(2*EI),
                static_theta_deg=math.degrees(moment*L/EI),
                a_tip=a_tip,a_stability=a_stability,a_sway=a_sway,a_grip=a_grip,
                a_max=a_max,v_max=v_max,a_test=a_test,
                test_margin=a_tip/a_test,
                sway_mm=1000*peak*delta_per_a*a_test,
                sway_deg=math.degrees(peak*theta_per_a*a_test),
                spot_mm=1000*peak*a_test*(delta_per_a+p['target_distance']*theta_per_a),
                image_px=p['focal_px']*peak*a_test*(theta_per_a+delta_per_a/p['target_distance']),
                axial_ratio=(mt+mp)*g/(math.pi**2*EI/(4*L*L)),
                limiting='摆角预算' if a_sway==a_max else '抗倾倒余量' if a_stability==a_max else '摩擦')

def response(t, omega, zeta):
    tt=np.maximum(t,0.); wd=omega*math.sqrt(1-zeta*zeta)
    return np.where(t>=0,1-np.exp(-zeta*omega*tt)*(np.cos(wd*tt)+zeta/math.sqrt(1-zeta*zeta)*np.sin(wd*tt)),0.)

def plot(case, low, high):
    blue='#1769aa'; pale='#d7e9f7'; orange='#b85b14'; green='#26734d'; gray='#5b6470'
    fig, axes=plt.subplots(2,2,figsize=(13,10.2))
    fig.subplots_adjust(left=.075,right=.97,bottom=.15,top=.77,wspace=.27,hspace=.47)
    fig.suptitle(case['id']+'  '+case['name'],x=.075,y=.98,ha='left',fontsize=21,fontweight='bold')
    fig.text(.075,.923,
        f"底盘 {COMMON['base_mass']:.2f} kg  ·  有效支撑半径 {COMMON['support_radius']*1000:.1f} mm  ·  杆自由长 {case['length']:.2f} m\n"
        f"铝管 Φ{case['diameter']*1000:.0f} × {case['wall']*1000:.1f} mm，管质量 {low['pole_mass']:.3f} kg  ·  云台 {case['gimbal_mass']:.2f} kg  ·  灯 {case['lamp_mass']:.2f} kg  ·  相机 0.03 kg",
        va='top',linespacing=1.65)
    fig.text(.075,.835,
        f"晃动峰值 {high['sway_mm']:.2f}–{low['sway_mm']:.2f} mm / {high['sway_deg']:.3f}–{low['sway_deg']:.3f}°     "
        f"保守合成加速度上界 {low['a_max']:.3f} m/s²     保守模型速度上界 {low['v_max']:.3f} m/s",
        color=blue,fontsize=12.5)
    a=np.linspace(0,max(.9,low['a_max']*1.1),300)
    ax=axes[0,0]
    ax.fill_between(a,high['peak_factor']*high['delta_per_a']*a*1000,low['peak_factor']*low['delta_per_a']*a*1000,color=pale,label='刚度 / 阻尼假设包络')
    ax.plot(a,low['peak_factor']*low['delta_per_a']*a*1000,color=blue,label='较软、低阻尼边界')
    ax.scatter([low['a_test']],[low['sway_mm']],s=48,color=orange,zorder=5,label='共同工况：0.25 m/s')
    ax.axvline(low['a_max'],color=green,ls='--',lw=1.4,label='保守加速度上界')
    ax.set(title='灯端新增侧移 · 阶跃峰值',xlabel='合成水平加速度 (m/s²)',ylabel='新增侧移峰值 (mm)',xlim=(0,a[-1]),ylim=(0,None))
    ax.legend(fontsize=9,loc='upper left')
    
    ax=axes[0,1]; xmax=max(.30,high['v_max']*1.08); v=np.linspace(0,xmax,400)
    av=np.hypot(v/COMMON['stop_time'],v*v/COMMON['turn_radius'])
    ax.fill_between(v,np.degrees(high['peak_factor']*high['theta_per_a']*av),np.degrees(low['peak_factor']*low['theta_per_a']*av),color=pale)
    ax.plot(v,np.degrees(low['peak_factor']*low['theta_per_a']*av),color=blue)
    ax.axhline(COMMON['dynamic_angle_deg'],color=orange,ls='--',label='新增摆角预算 0.1°')
    ax.axvline(COMMON['existing_speed_cap'],color=gray,ls=':',label='现有速度硬限 0.25 m/s')
    ax.scatter([COMMON['test_speed']],[low['sway_deg']],color=orange,s=48,zorder=5)
    ax.set(title='相机新增摆角 · 阶跃峰值',xlabel='最高速度 (m/s)，0.5 s 刹停、转弯半径 2 m',ylabel='新增摆角峰值 (°)',xlim=(0,xmax),ylim=(0,None))
    ax.legend(fontsize=9,loc='upper left')

    ax=axes[1,0]; t=np.linspace(0,4,4001); traces=[]
    for eta in np.linspace(.5,1.,11):
        for zeta in [.02,.035,.05]:
            q=model(case,eta,zeta)
            pulse=response(t,q['omega'],zeta)-response(t-COMMON['stop_time'],q['omega'],zeta)
            traces.append(1000*q['delta_per_a']*q['a_test']*pulse)
    traces=np.asarray(traces)
    ax.fill_between(t,traces.min(axis=0),traces.max(axis=0),color=pale,label='33 组参数扫描包络')
    q=model(case,.75,.035)
    pulse=response(t,q['omega'],.035)-response(t-COMMON['stop_time'],q['omega'],.035)
    ax.plot(t,1000*q['delta_per_a']*q['a_test']*pulse,color=blue,lw=1,label='中间参数示意')
    ax.axvline(.5,color=gray,ls=':',label='0.5 s 撤除等效加速度')
    ax.set(title='一次起停激励后的一阶弹性响应',xlabel='时间 (s)，等效加速度脉冲 0.501 m/s²',ylabel='相对静态平衡点侧移 (mm)',xlim=(0,4))
    ax.legend(fontsize=9,loc='upper right')

    ax=axes[1,1]
    lo_y=np.sqrt(np.maximum(0,low['a_max']**2-(v*v/COMMON['turn_radius'])**2))
    hi_y=np.sqrt(np.maximum(0,high['a_max']**2-(v*v/COMMON['turn_radius'])**2))
    ax.fill_between(v,0,lo_y,color='#e2f0e8',label='保守模型允许区域')
    ax.fill_between(v,lo_y,hi_y,color=pale,label='参数变化带')
    ax.plot(v,lo_y,color=green)
    ax.plot(v,v/COMMON['stop_time'],color=orange,ls='--',label='0.5 s 刹停所需制动')
    ax.scatter([low['v_max']],[low['v_max']/COMMON['stop_time']],color=green,s=55,zorder=5)
    ax.scatter([case['proposed_speed']],[case['proposed_accel']],color=blue,marker='s',s=45,zorder=5,label='拟用限幅组合')
    ymax=max(.12,high['a_max']*1.15)
    if .8<ymax: ax.axhline(.8,color=gray,ls=':',lw=1)
    ax.axvline(.25,color=gray,ls=':',lw=1)
    ax.set(title='速度与纵向加速度必须联合限制',xlabel='速度 (m/s)，转弯半径 2 m',ylabel='纵向加速度 / 制动幅值 (m/s²)',xlim=(0,xmax),ylim=(0,ymax))
    ax.legend(fontsize=9,loc='upper right')
    for ax in axes.flat:
        ax.grid(alpha=.18);ax.set_axisbelow(True)
    fig.text(.075,.043,
        '统一假设：水平地面、无风；刚度比例 0.5–1，阻尼比 0.02–0.05；抗倾倒力矩比 ≥ 2，新增摆角 ≤ 0.1°。\n'
        '曲线为均匀等效杆、小变形模型；阴影不是统计置信区间。未计地面冲击、轮胎摇摆、接头间隙和主动防抖；非实机认证。',
        fontsize=10,color=gray,linespacing=1.6)
    fig.savefig(OUT/f"case_{case['id']}.png",dpi=165)
    fig.savefig(OUT/f"case_{case['id']}.svg")
    plt.close(fig)

def main():
    results=[]
    for case in CASES:
        # Lower rigidity/lower damping gives the conservative dynamic bound.
        low=model(case,.5,.02); high=model(case,1.,.05)
        assert low['axial_ratio']<.1
        assert low['v_max']<=high['v_max']
        assert abs(math.hypot(low['v_max']/.5,low['v_max']**2/2)-low['a_max'])<1e-9
        actual=math.hypot(case['proposed_accel'],case['proposed_speed']**2/2)
        assert actual<=low['a_max'], 'Proposed combined limit violates the model'
        plot(case,low,high)
        result=dict(case=case,conservative=low,stiffer=high)
        results.append(result)
    (OUT/'results.json').write_text(json.dumps(dict(common=COMMON,results=results),ensure_ascii=False,indent=2),encoding='utf-8')
    fields=['case','pole_length_m','pole_mass_kg','lamp_mass_kg','gimbal_mass_kg','com_height_m',
            'sway_min_mm','sway_max_mm','angle_min_deg','angle_max_deg','resultant_accel_min_mps2',
            'resultant_accel_max_mps2','model_speed_min_mps','model_speed_max_mps','tip_accel_mps2',
            'tip_margin_at_test','frequency_min_hz','frequency_max_hz','spot_max_mm','image_max_px',
            'static_angle_max_deg','proposed_speed_mps','proposed_linear_accel_mps2']
    with (OUT/'summary.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        for r in results:
            c=r['case'];lo=r['conservative'];hi=r['stiffer']
            row=dict(zip(fields,[c['id'],c['length'],lo['pole_mass'],c['lamp_mass'],c['gimbal_mass'],lo['com_height'],
                hi['sway_mm'],lo['sway_mm'],hi['sway_deg'],lo['sway_deg'],lo['a_max'],hi['a_max'],lo['v_max'],hi['v_max'],
                lo['a_tip'],lo['test_margin'],lo['frequency_hz'],hi['frequency_hz'],lo['spot_mm'],lo['image_px'],
                lo['static_theta_deg'],c['proposed_speed'],c['proposed_accel']]))
            writer.writerow(row)
            print(json.dumps(row,ensure_ascii=False))

if __name__=='__main__':main()
