"""Plot measured free-vehicle Gazebo trajectories, without radial replication."""
from pathlib import Path
import sys, json
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from calculate_and_plot import plt

OUT=Path(__file__).resolve().parent
NAMES={'straight':'平地直行 → 刹车','turn':'半径 2 m 转弯 → 刹车','bump':'左轮越过 5 mm 凸条 → 刹车'}
def load(name):
    a=np.genfromtxt(OUT/(name+'.csv'),names=True,delimiter=',')
    assert len(a)>15000 and np.all(np.isfinite(a.view(float)))
    assert a['t'][-1]>30.99
    rest=(a['t']>=19)&(a['t']<20)
    active=a['t']>=20
    # Remove commanded translation/yaw, retaining actual chassis pitch/roll
    # and flexible mast response. Reference is settled loaded equilibrium.
    yaw=Rotation.from_euler('z',-a['base_yaw'])
    base=np.column_stack([a['base_'+v] for v in 'xyz'])
    result={'raw':a,'time':a['t'][active]-20,'active':active}
    metrics={}
    for body in ('lamp','camera'):
        position=np.column_stack([a[body+'_'+v] for v in 'xyz'])
        local=yaw.apply(position-base)
        delta=(local-local[rest].mean(axis=0))*1000
        result[body]=delta[active]
        orientation=Rotation.from_euler('xyz',np.column_stack([a[body+'_'+v] for v in ('roll','pitch','yaw')]))
        relative=yaw*orientation
        reference=relative[rest].mean()
        angle=np.rad2deg((reference.inv()*relative).magnitude())
        result[body+'_angle']=angle[active]
        radius=np.linalg.norm(delta[active,:2],axis=1)
        metrics[body+'_peak_horizontal_mm']=float(radius.max())
        metrics[body+'_forward_range_mm']=[float(x) for x in (delta[active,0].min(),delta[active,0].max())]
        metrics[body+'_lateral_range_mm']=[float(x) for x in (delta[active,1].min(),delta[active,1].max())]
        metrics[body+'_peak_attitude_change_deg']=float(angle[active].max())
        metrics[body+'_rest_motion_peak_to_peak_mm']=float(np.ptp(delta[rest,:2],axis=0).max())
    velocity=np.sqrt(a['base_vx']**2+a['base_vy']**2)
    metrics['peak_actual_speed_mps']=float(velocity[active].max())
    metrics['base_max_roll_deg']=float(np.rad2deg(np.abs(a['base_roll'][active])).max())
    metrics['base_max_pitch_deg']=float(np.rad2deg(np.abs(a['base_pitch'][active])).max())
    metrics['end_base_height_m']=float(a['base_z'][-1])
    metrics['contacts']={}
    for wheel in ('left','right','front','rear'):
        contact=a[wheel+'_contacts'][active]>0
        absent=(~contact).astype(int)
        edges=np.diff(np.r_[0,absent,0])
        lengths=np.where(edges==-1)[0]-np.where(edges==1)[0]
        metrics['contacts'][wheel]={'fraction_contact':float(contact.mean()),
            'max_continuous_no_contact_s':float(max(lengths,default=0)*.002),
            'max_bottom_height_above_flat_floor_mm':float(a[wheel+'_gap'][active].max()*1000)}
    return result,metrics

def main():
    data={};metrics={}
    for name in NAMES:data[name],metrics[name]=load(name)
    validation={}
    for name in ('straight_dt_half','bump_dt_half','straight_12seg'):
        logfile=OUT/(name+'.log')
        if not logfile.exists() or 'Finished' not in logfile.read_text():continue
        other,values=load(name)
        original=metrics['bump' if name.startswith('bump') else 'straight']
        validation[name]={'metrics':values,'lamp_peak_relative_difference':abs(values['lamp_peak_horizontal_mm']/original['lamp_peak_horizontal_mm']-1)}
    summary={'engine':'Gazebo Fortress 6.18.0 / ignition-physics5 DART',
             'model':'Free rigid chassis, two torque-driven wheels, two low-friction spherical caster surrogates, 6-segment two-axis spring mast, locked gimbal',
             'D_parameters':{'pole_length_m':1.8,'tube_outer_diameter_mm':30,'tube_wall_mm':1.5,'E_Pa':69e9,'EI_scale':.5,'target_first_mode_damping_ratio':.02,'lamp_mass_kg':1.42,'gimbal_mass_kg':.7,'camera_mass_kg':.03,'low_mounted_mass_kg':13.75,'friction':.5,'dt_s':.0002},
             'input':'20 s settling; 2 s ramp to 0.25 m/s; 3 s cruise; 0.5 s braking; 5.5 s hold; wheel PI torque control, no base trajectory imposed',
             'displacement_definition':'Head minus base translation, rotated by inverse actual base yaw, minus loaded rest mean over t=19..20 s. Includes chassis roll/pitch and mast bending; excludes commanded vehicle travel/yaw.',
             'limitations':['Assumed material, joint compliance, damping and friction, not calibrated hardware.','Gimbal locked: no stabilization, backlash, gear/motor dynamics or rendered camera images.','No tire deformation, detailed caster swivel or roughness except explicit strip.','Contact counts are recorded at 500 Hz. Engine returned no usable contact force wrench; zero force columns must not be interpreted as unloading.','Bottom height is relative to flat floor; on the raised strip positive height alone does not mean wheel lift.','Three test cases do not determine safe speed/acceleration limits.'],
             'cases':metrics,'validation':validation}
    (OUT/'results.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    fig,axes=plt.subplots(2,3,figsize=(16,10.8),gridspec_kw={'height_ratios':[1.25,1]})
    fig.subplots_adjust(left=.065,right=.975,bottom=.17,top=.80,wspace=.30,hspace=.42)
    fig.suptitle('Gazebo 整车仿真：直接记录灯头的二维晃动轨迹',x=.065,y=.975,ha='left',fontsize=22,fontweight='bold')
    fig.text(.065,.931,'D 组｜1.8 m 高杆 · Φ30 × 1.5 mm · 灯 1.42 kg · 云台 0.70 kg · 目标车速 0.25 m/s',fontsize=12.5,color='#394653')
    fig.text(.065,.898,'轮子扭矩驱动车辆；计算接触、车身倾斜和杆的弹性变形。云台固定，图中没有人为扩展的圆。',fontsize=12,color='#53616e')
    fig.text(.065,.861,'轨迹已扣除车辆平移和转向，以静态承重后的灯头位置为原点；各图横纵轴均等比例。',fontsize=11,color='#53616e')
    for j,(name,label) in enumerate(NAMES.items()):
        item=data[name];m=metrics[name];ax=axes[0,j]
        p=item['lamp'];c=item['camera'];t=item['time']
        ax.plot(p[:,1],p[:,0],color='#28758a',lw=.8,alpha=.7,zorder=2)
        dots=ax.scatter(p[::8,1],p[::8,0],c=t[::8],cmap='viridis',vmin=0,vmax=11,s=5,zorder=3)
        ax.plot(c[:,1],c[:,0],color='#bd651d',lw=.7,alpha=.5,ls='--',label='相机位置')
        ax.plot(0,0,'+',color='#222',ms=8,zorder=4)
        lim=max(5,np.ceil(np.max(np.abs(p[:,:2]))/5)*5)*1.12
        ax.set(xlim=(-lim,lim),ylim=(-lim,lim),xlabel='左右偏移 (mm)',ylabel='前后偏移 (mm)')
        ax.set_aspect('equal',adjustable='box')
        ax.set_title(label+f"\n灯头峰值 {m['lamp_peak_horizontal_mm']:.1f} mm",loc='left',fontsize=12.5,pad=12)
        ax.grid(alpha=.22)
        ax.legend(loc='lower right',fontsize=9,framealpha=.9)
        ax=axes[1,j];a=item['raw'];active=item['active']
        ax.plot(t,np.rad2deg(a['base_pitch'][active]),color='#b76b22',lw=1,label='车身前后倾')
        ax.plot(t,np.rad2deg(a['base_roll'][active]),color='#3469a4',lw=1,label='车身左右倾')
        ax.axvspan(5,5.5,color='#777',alpha=.13,label='刹车指令')
        ax.set(xlim=(0,11),xlabel='开始行驶后时间 (s)',ylabel='车身倾角 (°)')
        if max(m['base_max_roll_deg'],m['base_max_pitch_deg'])<.001:ax.set_ylim(-.01,.01)
        ax.grid(alpha=.2)
        ax.legend(loc='upper right',fontsize=9,framealpha=.9)
        ax.set_title(f"相机姿态变化峰值 {m['camera_peak_attitude_change_deg']:.2f}°",loc='left',fontsize=11)
    cax=fig.add_axes([.40,.068,.27,.014])
    cb=fig.colorbar(dots,cax=cax,orientation='horizontal');cb.set_label('灯头轨迹颜色：开始行驶后时间 (s)',fontsize=10);cb.ax.tick_params(labelsize=9)
    fig.text(.065,.020,'假设参数下的被动动力学试验，未校准实物。各轨迹图刻度不同，比较幅度请看坐标与峰值；不能据此给出安全速度上限。',fontsize=10,color='#65717c')
    fig.savefig(OUT/'D_full_vehicle_trajectories.png',dpi=180)
    fig.savefig(OUT/'D_full_vehicle_trajectories.svg')
    plt.close(fig)
    # A shared-scale inset-style comparison prevents visual size alone from
    # suggesting equal amplitudes in the separate detailed trajectory panels.
    fig,ax=plt.subplots(figsize=(8,8.5))
    colors=['#3973a4','#55935c','#b66b24']
    for (name,label),color in zip(NAMES.items(),colors):
        p=data[name]['lamp'];ax.plot(p[:,1],p[:,0],lw=.85,color=color,label=label)
    ax.plot(0,0,'+',color='#222');ax.grid(alpha=.2);ax.set_aspect('equal','box')
    ax.set(xlabel='左右偏移 (mm)',ylabel='前后偏移 (mm)',title='D 组整车仿真｜三种工况，同一刻度')
    ax.legend(loc='best',fontsize=10);fig.tight_layout()
    fig.savefig(OUT/'D_same_scale.png',dpi=180);plt.close(fig)
    fig,axes=plt.subplots(2,1,figsize=(12,7),sharex=True)
    fig.subplots_adjust(left=.10,right=.97,top=.88,bottom=.17,hspace=.25)
    a=data['bump']['raw'];t=a['t']-20;show=(t>=2)&(t<=4)
    wheel_names={'left':'左驱动轮','right':'右驱动轮','front':'前脚轮','rear':'后脚轮'}
    colors=['#7557a8','#4b9160','#347aa4','#bb702c']
    for j,((wheel,label),color) in enumerate(zip(wheel_names.items(),colors)):
        contact=a[wheel+'_contacts']>0
        axes[0].step(t[show],j+.55*contact[show],where='post',color=color,lw=1.1)
        axes[1].plot(t[show],1000*a[wheel+'_gap'][show],color=color,lw=1.2,label=label)
    axes[0].set_yticks(np.arange(4)+.275,list(wheel_names.values()))
    axes[0].set_title('每条线上位 = 接触，下位 = 未接触；记录间隔 2 ms',loc='left',fontsize=11)
    axes[1].set(xlim=(2,4),xlabel='开始行驶后时间 (s)',ylabel='轮底高于平地 (mm)')
    axes[1].legend(ncol=4,fontsize=10);axes[1].grid(alpha=.25)
    fig.suptitle('单侧过坎：实际轮地接触与脚轮离地',fontsize=18,x=.10,ha='left')
    fig.text(.10,.055,'左轮爬上 5 mm 凸条时，轮底高于平地仍可保持接触；前后脚轮位于平地上，失去接触并抬高才表示离地。',fontsize=10,color='#53616e')
    fig.savefig(OUT/'D_bump_contacts.png',dpi=180);plt.close(fig)
    print(json.dumps({'cases':metrics,'validation':validation},ensure_ascii=False,indent=2))

if __name__=='__main__':main()
