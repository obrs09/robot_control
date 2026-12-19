"""Three comparable 2x2 figures from actual Gazebo position histories."""
from pathlib import Path
import csv, json, math, hashlib
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
from plot_results import load, plt, OUT as HERE

OUT=HERE/'abcd'
CASES=json.loads((HERE/'vehicle_cases.json').read_text(encoding='utf-8'))
TITLES={'straight':'平地直行与刹车','turn':'半径 2 m 转弯与刹车','bump':'左轮越过 5 mm 凸条与刹车'}

def verify_model(run):
    world=ET.parse(HERE/run['model']).getroot().find('world')
    vehicle=world.find("model[@name='lighting_robot']")
    case=CASES[run['case']]
    assert math.isclose(float(world.findtext('physics/max_step_size')),run['dt_s'])
    assert (world.find("model[@name='left_wheel_strip']") is not None)==(run['scenario']=='bump')
    for name,mass in [('lamp',case['lamp_mass']),('gimbal',case['gimbal_mass']),('camera',.03),('base',12.05)]:
        assert math.isclose(float(vehicle.findtext(f"link[@name='{name}']/inertial/mass")),mass)
    dims=np.fromstring(vehicle.findtext("link[@name='lamp']/collision/geometry/box/size"),sep=' ')
    np.testing.assert_allclose(dims,case['lamp_dims'],rtol=1e-12)
    poles=[link for link in vehicle.findall('link') if link.attrib['name'].startswith('pole_')]
    assert len(poles)==run['segments']
    pole_mass=sum(float(link.findtext('inertial/mass')) for link in poles)
    expected=2700*math.pi*((case['diameter']/2)**2-(case['diameter']/2-case['wall'])**2)*case['length']
    assert math.isclose(pole_mass,expected,rel_tol=1e-12)

def nice_limit(value):
    value=max(value*1.15,.01)
    step=10**math.floor(math.log10(value))
    return math.ceil(value/step*2)/2*step

def draw(ax,item,limit,inset=False):
    p=item['lamp'];c=item['camera'];t=item['time']
    ax.plot(p[:,1],p[:,0],color='#337889',lw=.75,alpha=.7,zorder=2)
    dots=ax.scatter(p[::5,1],p[::5,0],c=t[::5],cmap='viridis',vmin=0,vmax=11,
                    s=3 if inset else 6,zorder=3)
    ax.plot(c[:,1],c[:,0],color='#d07b25',lw=.75,ls='--',alpha=.9,zorder=4)
    ax.plot(0,0,'+',color='#27333e',ms=5 if inset else 7,zorder=5)
    ax.set(xlim=(-limit,limit),ylim=(-limit,limit))
    ax.set_aspect('equal',adjustable='box');ax.grid(color='#ccd3d9',alpha=.5,lw=.6)
    ax.tick_params(labelsize=8 if inset else 11)
    if inset:
        ax.xaxis.set_major_locator(MaxNLocator(3));ax.yaxis.set_major_locator(MaxNLocator(3))
        for spine in ax.spines.values():spine.set_visible(True);spine.set_color('#a8b1b9')
    return dots

def main():
    manifest=json.loads((OUT/'run_manifest.json').read_text())
    data={};metrics={};validations={};rows=[]
    for run in manifest['runs']:
        verify_model(run)
        path=HERE/run['trajectory']
        assert hashlib.sha256(path.read_bytes()).hexdigest()==run['trajectory_sha256']
        item,m=load(str(Path(run['trajectory']).with_suffix('')))
        raw=item['raw'];active=item['active'];rest=(raw['t']>=19)&(raw['t']<20)
        rb=Rotation.from_euler('xyz',np.column_stack([raw['base_'+v] for v in ('roll','pitch','yaw')]))
        ry=Rotation.from_euler('z',-raw['base_yaw'])
        offset=np.column_stack([raw['lamp_'+v]-raw['base_'+v] for v in 'xyz'])
        loaded_local=rb.inv().apply(offset)[rest].mean(axis=0)
        body_only=ry.apply(rb.apply(np.tile(loaded_local,(len(raw),1))))
        body_only=(body_only-body_only[rest].mean(axis=0))*1000
        flex_only=item['lamp']-body_only[active]
        m['lamp_peak_chassis_tilt_component_mm']=float(np.linalg.norm(body_only[active,:2],axis=1).max())
        m['lamp_peak_flex_component_mm']=float(np.linalg.norm(flex_only[:,:2],axis=1).max())
        case=run['case'];scenario=run['scenario']
        if run['validation']:
            validations[run['name']]=dict(metrics=m,dt_s=run['dt_s'],segments=run['segments'])
            continue
        data[case,scenario]=item;metrics.setdefault(case,{})[scenario]=m
        rows.append(dict(case=case,scenario=scenario,
                         lamp_peak_mm=m['lamp_peak_horizontal_mm'],
                         camera_peak_mm=m['camera_peak_horizontal_mm'],
                         camera_attitude_peak_deg=m['camera_peak_attitude_change_deg'],
                         actual_peak_speed_mps=m['peak_actual_speed_mps'],
                         base_roll_peak_deg=m['base_max_roll_deg'],
                         base_pitch_peak_deg=m['base_max_pitch_deg'],
                         front_caster_max_lift_mm=m['contacts']['front']['max_bottom_height_above_flat_floor_mm'],
                         rear_caster_max_lift_mm=m['contacts']['rear']['max_bottom_height_above_flat_floor_mm']))
        # The prescribed experiment must actually have reached cruise speed,
        # and the rest reference must be quieter than the measured response.
        assert .20<m['peak_actual_speed_mps']<1
        assert m['lamp_rest_motion_peak_to_peak_mm']<max(.01,m['lamp_peak_horizontal_mm']*.01)
        assert abs(item['raw']['base_x'][-1]-item['raw']['base_x'][0])>.5
        # A vanished contact signal throughout would invalidate lift claims.
        rest=(item['raw']['t']>=19)&(item['raw']['t']<20)
        assert all(np.any(item['raw'][wheel+'_contacts'][rest]>0) for wheel in ('left','right','front','rear'))
    assert len(data)==12
    for value in validations.values():
        value['lamp_peak_relative_difference']=abs(value['metrics']['lamp_peak_horizontal_mm']/metrics['A']['bump']['lamp_peak_horizontal_mm']-1)

    plot_scales={}
    for scenario,title in TITLES.items():
        lim=nice_limit(max(np.max(np.abs(data[c,scenario]['lamp'][:,:2])) for c in CASES))
        plot_scales[scenario]={'main_axis_limits_mm':[-lim,lim],'insets':{}}
        fig,axes=plt.subplots(2,2,figsize=(12.6,13.2))
        fig.subplots_adjust(left=.09,right=.96,bottom=.145,top=.765,wspace=.23,hspace=.43)
        fig.suptitle('Gazebo 整车仿真｜'+title,x=.09,y=.976,ha='left',fontsize=21,fontweight='bold')
        fig.text(.09,.937,'A–D 实际二维晃动轨迹 · 目标车速 0.25 m/s · 云台固定 · 同一底盘和驱动控制',fontsize=12,color='#3b4a57')
        fig.text(.09,.906,'2 s 加速 → 3 s 巡航 → 0.5 s 刹车；扣除车辆平移及转向，保留车身倾斜与杆弯曲。',fontsize=11,color='#53616e')
        fig.text(.09,.877,f'四个主图同为 ±{lim:g} mm，横纵轴等比例；局部放大图另标范围。',fontsize=11,color='#53616e')
        fig.legend(handles=[Line2D([0],[0],color='#337889',lw=1.8,label='灯头轨迹（颜色表示时间）'),
                            Line2D([0],[0],color='#d07b25',lw=1.2,ls='--',label='相机位置轨迹')],
                   loc='upper left',bbox_to_anchor=(.082,.857),ncol=2,frameon=False,fontsize=11)
        for ax,(case,p) in zip(axes.flat,CASES.items()):
            item=data[case,scenario];m=metrics[case][scenario]
            dots=draw(ax,item,lim)
            ax.set_xlabel('左右偏移 (mm)',fontsize=11);ax.set_ylabel('前后偏移 (mm)',fontsize=11)
            ax.set_title(f"{case}  {p['name']}\n杆 {p['length']:.1f} m · Φ{p['diameter']*1000:.0f} mm · 灯 {p['lamp_mass']:.2f} kg · 云台 {p['gimbal_mass']:.2f} kg",
                         loc='left',fontsize=11.5,pad=14,linespacing=1.55)
            ax.text(.035,.96,f"灯头峰值 {m['lamp_peak_horizontal_mm']:.2f} mm\n相机峰值 {m['camera_peak_horizontal_mm']:.2f} mm\n相机姿态 {m['camera_peak_attitude_change_deg']:.3f}°",
                    transform=ax.transAxes,va='top',fontsize=10.5,color='#34424e',linespacing=1.6,
                    bbox=dict(facecolor='white',edgecolor='none',alpha=.93,pad=2),zorder=10)
            peak=np.max(np.abs(item['lamp'][:,:2]))
            if peak<lim*.28:
                local_lim=nice_limit(peak)
                inset=ax.inset_axes([.61,.61,.35,.35]);draw(inset,item,local_lim,True)
                inset.set_title(f'放大 ±{local_lim:g} mm',fontsize=9,pad=5)
                plot_scales[scenario]['insets'][case]=[-local_lim,local_lim]
            ax.text(.035,.035,f"仿真峰速 {m['peak_actual_speed_mps']:.3f} m/s",transform=ax.transAxes,
                    fontsize=9.5,color='#65717c',bbox=dict(facecolor='white',edgecolor='none',alpha=.9,pad=2),zorder=10)
        cax=fig.add_axes([.32,.082,.41,.014]);cb=fig.colorbar(dots,cax=cax,orientation='horizontal')
        cb.set_label('开始行驶后时间 (s)',fontsize=10);cb.ax.tick_params(labelsize=9)
        fig.text(.09,.030,'六段弹性杆、刚性轮胎、理想地面；材料与阻尼为假设值。未校准实物，结果不等于安全速度或倾倒极限。',fontsize=9.5,color='#65717c')
        fig.savefig(OUT/f'ABCD_{scenario}_2x2.png',dpi=185)
        fig.savefig(OUT/f'ABCD_{scenario}_2x2.svg')
        plt.close(fig)

    base=json.loads((HERE/'results.json').read_text(encoding='utf-8'))
    summary=dict(engine=base['engine'],model=base['model'],parameters=CASES,
                 common=base['D_parameters'],input=base['input'],
                 displacement_definition=base['displacement_definition'],limitations=base['limitations'],
                 damping_note='All cases use beta*K damping with beta=2*0.02/(2*pi*f_ref); f_ref is the earlier FE first-mode frequency for that case. D retains the exact prior beta.',
                 component_note='Chassis tilt component holds the loaded-equilibrium lamp offset rigid in the base frame. Flex component is the remaining horizontal displacement. Their peaks occur at different times and must not be added.',
                 cases=metrics,new_validation=validations,prior_D_validation=base['validation'],plot_scales=plot_scales)
    for field in ('pole_length_m','tube_outer_diameter_mm','lamp_mass_kg','gimbal_mass_kg'):
        summary['common'].pop(field)
    (OUT/'results.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    with (OUT/'summary.csv').open('w',newline='',encoding='utf-8-sig') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(sorted(rows,key=lambda x:(x['case'],x['scenario'])))
    print(json.dumps({'summary':rows,'validation':{k:v['lamp_peak_relative_difference'] for k,v in validations.items()}},indent=2))

if __name__=='__main__':main()
