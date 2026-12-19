"""A-D vehicles with free chassis, contacting wheels, and passive segmented mast."""
from pathlib import Path
import math
import argparse
import json

HERE=Path(__file__).resolve().parent
parser=argparse.ArgumentParser()
parser.add_argument('--case',choices=list('ABCD'),default='D')
parser.add_argument('--segments',type=int,default=6)
parser.add_argument('--dt',type=float,default=.0002)
parser.add_argument('--bump',action='store_true')
parser.add_argument('--name')
parser.add_argument('--output-dir',type=Path,default=HERE)
args=parser.parse_args()
case=json.loads((HERE/'vehicle_cases.json').read_text(encoding='utf-8'))[args.case]
args.name=args.name or args.case+('_bump' if args.bump else '_flat')
args.output_dir.mkdir(parents=True,exist_ok=True)
N=args.segments;L=case['length'];le=L/N;ro=case['diameter']/2;ri=ro-case['wall'];rho=2700
assert N>0 and args.dt>0 and 0<ri<ro
mass=rho*math.pi*(ro*ro-ri*ri)*le
EI=.5*69e9*math.pi*(ro**4-ri**4)/4
# Same target first-mode damping ratio as D, using each design's earlier
# FE reference frequency. A fixed D beta would overdamp the shorter poles.
beta=2*.02/(2*math.pi*case['reference_frequency_hz'])

def inertial(m,ix,iy,iz,pose='0 0 0 0 0 0'):
    return f'<inertial><pose>{pose}</pose><mass>{m}</mass><inertia><ixx>{ix}</ixx><iyy>{iy}</iyy><izz>{iz}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>'
def box_inertia(m,sx,sy,sz):return inertial(m,m*(sy*sy+sz*sz)/12,m*(sx*sx+sz*sz)/12,m*(sx*sx+sy*sy)/12)
def geometry(kind,values):
    if kind=='box':return f'<box><size>{values}</size></box>'
    if kind=='sphere':return f'<sphere><radius>{values}</radius></sphere>'
    r,l=values;return f'<cylinder><radius>{r}</radius><length>{l}</length></cylinder>'
def shape(name,geom,pose='0 0 0 0 0 0',color='.2 .4 .65 1',mu=.5,collide=True):
    s=f'<visual name="{name}"><pose>{pose}</pose><geometry>{geom}</geometry><material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>'
    if collide:s+=f'<collision name="{name}"><pose>{pose}</pose><geometry>{geom}</geometry><surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>'
    return s
def link(name,pose,iner,shape_):return f'<link name="{name}"><pose>{pose}</pose>{iner}{shape_}</link>'
def fixed(name,parent,child):return f'<joint name="{name}" type="fixed"><parent>{parent}</parent><child>{child}</child></joint>'
parts=[]
parts.append(link('base','0 0 .22 0 0 0',box_inertia(12.05,.5,.36,.16),shape('body',geometry('box','.5 .36 .16'))))
for name,y in [('left',.23),('right',-.23)]:
    sensor=f'<sensor name="{name}_contact" type="contact"><always_on>true</always_on><update_rate>0</update_rate><contact><collision>wheel_collision</collision></contact></sensor>'
    parts.append(link(name+'_wheel',f'0 {y} .12 0 0 0',inertial(.7,.003,.00504,.003),shape('wheel_collision',geometry('cylinder',(.12,.05)),f'0 0 0 {math.pi/2} 0 0',color='.1 .12 .15 1')+sensor))
    parts.append(f'<joint name="{name}_drive" type="revolute"><parent>base</parent><child>{name}_wheel</child><axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper><effort>4</effort><velocity>20</velocity></limit></axis></joint>')
for name,x in [('front',.19),('rear',-.19)]:
    sensor=f'<sensor name="{name}_contact" type="contact"><always_on>true</always_on><update_rate>0</update_rate><contact><collision>caster_collision</collision></contact></sensor>'
    parts.append(link(name+'_caster',f'{x} 0 .04 0 0 0',inertial(.15,.000096,.000096,.000096),shape('caster_collision',geometry('sphere',.04),color='.15 .15 .15 1',mu=.001)+sensor))
    parts.append(fixed(name+'_mount','base',name+'_caster'))
for i in range(N):
    z=.30+i*le
    # Rigid segment origin is its lower end; mass/shape is at midspan.
    ix=mass*(3*(ro*ro+ri*ri)+le*le)/12;iz=mass*(ro*ro+ri*ri)/2
    parts.append(link(f'pole_{i}',f'0 0 {z} 0 0 0',inertial(mass,ix,ix,iz,f'0 0 {le/2} 0 0 0'),
                      shape('tube',geometry('cylinder',(ro,le*.995)),f'0 0 {le/2} 0 0 0',color='.65 .68 .72 1')))
    k=EI/le*(2 if i==0 else 1);d=beta*k
    def axis(tag,xyz):return f'<{tag}><xyz>{xyz}</xyz><dynamics><spring_reference>0</spring_reference><spring_stiffness>{k}</spring_stiffness><damping>{d}</damping></dynamics><limit><lower>-1.2</lower><upper>1.2</upper></limit></{tag}>'
    parts.append(f'<joint name="flex_{i}" type="universal"><parent>{"base" if i==0 else "pole_"+str(i-1)}</parent><child>pole_{i}</child>{axis("axis","1 0 0")}{axis("axis2","0 1 0")}</joint>')
H=.3+L
parts.append(link('gimbal',f'0 0 {H} 0 0 0',box_inertia(case['gimbal_mass'],.10,.10,.06),shape('housing',geometry('box','.10 .10 .06'),color='.1 .5 .45 1')))
parts.append(fixed('gimbal_mount',f'pole_{N-1}','gimbal'))
parts.append(link('lamp',f'.05 0 {H+.08} 0 0 0',box_inertia(case['lamp_mass'],*case['lamp_dims']),shape('lamp_body',geometry('box',' '.join(map(str,case['lamp_dims']))),color='.8 .65 .18 1')))
parts.append(fixed('locked_tilt','gimbal','lamp'))
parts.append(link('camera',f'.10 0 {H-.02} 0 0 0',box_inertia(.03,.025,.04,.025),shape('camera_body',geometry('box','.025 .04 .025'),color='.1 .2 .4 1')))
parts.append(fixed('camera_mount','gimbal','camera'))
ground='<model name="ground"><static>true</static><link name="ground_link">'+shape('floor','<plane><normal>0 0 1</normal><size>30 30</size></plane>',color='.72 .74 .77 1')+'</link></model>'
bump=''
if args.bump:bump='<model name="left_wheel_strip"><static>true</static>'+link('strip','.45 .23 .0025 0 0 0',box_inertia(1,.04,.12,.005),shape('strip_surface',geometry('box','.04 .12 .005'),color='.8 .2 .2 1'))+'</model>'
world=f'''<?xml version="1.0"?>
<sdf version="1.8"><world name="vehicle_dynamics">
<gravity>0 0 -9.81</gravity>
<physics name="physics" type="ignored"><max_step_size>{args.dt}</max_step_size><real_time_factor>0</real_time_factor></physics>
<plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
<plugin filename="ignition-gazebo-contact-system" name="ignition::gazebo::systems::Contact"/>
<plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
<light name="sun" type="directional"><pose>0 0 10 0 0 0</pose><diffuse>.9 .9 .9 1</diffuse><direction>-.3 -.4 -1</direction></light>
{ground}{bump}
<model name="lighting_robot"><pose>0 0 .001 0 0 0</pose><self_collide>false</self_collide>{''.join(parts)}</model>
</world></sdf>'''
(args.output_dir/(args.name+'.sdf')).write_text(world,encoding='utf-8')
metadata=dict(case_id=args.case,parameters=case,segments=N,dt_s=args.dt,bump=args.bump,
              pole_mass_kg=mass*N,EI_Nm2=EI,stiffness_proportional_damping_s=beta,
              damping_note='Target zeta=0.02 at the design-specific FE reference frequency; approximate, not hardware calibrated.',
              low_mounted_mass_kg=13.75,camera_mass_kg=.03)
(args.output_dir/(args.name+'.json')).write_text(json.dumps(metadata,ensure_ascii=False,indent=2),encoding='utf-8')
print(f'{args.name}.sdf: free chassis, {N} two-axis spring joints, dt={args.dt}, bump={args.bump}')
