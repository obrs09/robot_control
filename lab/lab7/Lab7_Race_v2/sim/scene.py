"""MuJoCo field generator. The arm link frames follow the supplied Lab 6 D-H table."""
import math
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from lite6_fk import DH_ROWS

ACCENTS = [(0.08,.49,.49),(.78,.37,.14),(.22,.39,.66)]
BASE_Z = .47
# Physical fixture geometry is independent of the configured commanded release TCP.
MOUTH = np.array([.335,.01,0.])
BIN_FLOOR = .111
BIN_HALF = np.array([.132,.112])


def fmt(value):
    if isinstance(value,str):
        return value
    return ' '.join(f'{n:.9g}' for n in np.atleast_1d(value))


def node(parent, tag, **attrs):
    return ET.SubElement(parent,tag,{k:fmt(v) for k,v in attrs.items()})


def quat(rotation):
    x,y,z,w = rotation.as_quat()
    return [w,x,y,z]


def camera(parent,name,eye,target,up=(0,0,1),fovy=37):
    eye,target = np.array(eye),np.array(target)
    back = eye-target
    back = back/np.linalg.norm(back)
    right = np.cross(up,back)
    right /= np.linalg.norm(right)
    y = np.cross(back,right)
    return node(parent,'camera',name=name,pos=eye,xyaxes=np.r_[right,y],fovy=fovy)


def box(parent,name,pos,size,rgb,**attrs):
    return node(parent,'geom',type='box',name=name,pos=pos,size=size,rgba=[*rgb,1],**attrs)


def arm_frame(st):
    if 'sim_chute_inlet_xy_m' in st:
        inlet, outlet = (np.asarray(st['sim_chute_'+end+'_xy_m'], dtype=float) for end in ('inlet','outlet'))
        direction = outlet - inlet
        if np.linalg.norm(direction) < .01:
            raise ValueError('Simulated chute inlet and outlet must have distinct floor projections')
        rotation = Rotation.from_euler('z', math.atan2(direction[1], direction[0]))
        return np.r_[inlet, BASE_Z] - rotation.apply(MOUTH), rotation
    dock = st.get('sim_fixture_dock_pose',st['dock_pose'])
    yaw = dock[2]+math.pi
    rotation = Rotation.from_euler('z',yaw)
    offset = st.get('sim_dock_in_arm_xy_m',[MOUTH[0]+.352,MOUTH[1]])
    outlet_reference = [*offset,0.]
    origin = np.r_[dock[:2],BASE_Z]-rotation.apply(outlet_reference)
    return origin,rotation


def chute_end_in_arm(st):
    length_xy = (math.dist(st['sim_chute_inlet_xy_m'],st['sim_chute_outlet_xy_m'])
                 if 'sim_chute_inlet_xy_m' in st else .304)
    return np.asarray(st.get('sim_chute_end_base_m',MOUTH+[length_xy,0,.222-BASE_Z]))


def make_station(world,act,equality,st,name,index,rng):
    accent = ACCENTS[index]
    origin,rotation = arm_frame(st)
    frame = node(world,'body',name=name+'_fixture',pos=origin,quat=quat(rotation))
    deck_z = st['table_z_m']
    box(frame,name+'_deck',[.12,0,deck_z-.015],[.185,.158,.015],(.82,.81,.73),friction=[.85,.005,.001])
    for i,(x,y) in enumerate([(-.035,-.135),(-.035,.135),(.283,-.135),(.283,.135)]):
        box(frame,f'{name}_leg{i}',[x,y,-BASE_Z/2],[.014,.014,BASE_Z/2-.012],(.28,.35,.37))
    # Open inclined channel. The cube must fall under gravity, slide down and enter the tray.
    begin = np.asarray(st.get('sim_chute_start_base_m',MOUTH+[-.030,0,.013]))
    end = chute_end_in_arm(st)
    dx,dy,dz=end-begin
    horizontal=math.hypot(dx,dy)
    if horizontal<=0 or dz>=0:
        raise ValueError('The simulated chute must run downhill')
    tilt = math.atan2(-dz,horizontal)
    heading=Rotation.from_euler('z',math.atan2(dy,dx))
    ramp = node(frame,'body',pos=(begin+end)/2,quat=quat(heading*Rotation.from_euler('y',tilt)))
    length = math.hypot(horizontal,dz)/2
    box(ramp,name+'_chute',[0,0,-.004],[length,.044,.004],(.62,.72,.72),friction=[.23,.001,.0001])
    for j,side in enumerate((-.046,.046)):
        box(ramp,f'{name}_rail{j}',[0,side,.015],[length,.003,.019],accent,friction=[.23,.001,.0001])
    # Each hinge is followed by its fixed D-H offset. Only suction couples the tool to a cube.
    parent = frame
    for j,(offset,d,alpha,a) in enumerate(DH_ROWS):
        joint_body = node(parent,'body',name=f'{name}_axis{j}',gravcomp=1)
        node(joint_body,'joint',name=f'{name}_j{j}',type='hinge',axis=[0,0,1],
             armature=.015,damping=1)
        offset_r = Rotation.from_euler('z',offset,degrees=True)
        link_end = offset_r.apply([a,0,d])
        mesh_color = accent if j in (1,3) else (.78,.82,.83)
        if np.linalg.norm(link_end)>.001:
            node(joint_body,'geom',type='capsule',fromto=np.r_[[0,0,0],link_end],
                 size=.019 if j<4 else .012,rgba=[*mesh_color,1],
                 contype=0,conaffinity=0,mass=.20)
        node(joint_body,'geom',type='sphere',size=.025 if j<4 else .016,
             rgba=[.20,.25,.27,1],contype=0,conaffinity=0,mass=.075)
        parent = node(joint_body,'body',name=f'{name}_link{j+1}',pos=link_end,
                      quat=quat(offset_r*Rotation.from_euler('x',alpha,degrees=True)))
        node(act,'position',name=f'{name}_drive{j}',joint=f'{name}_j{j}',kp=170,kv=12)
    tool = node(parent,'body',name=name+'_tool')
    node(tool,'geom',name=name+'_cup',type='cylinder',pos=[0,0,-.004],size=[.012,.004],
         rgba=[.05,.20,.20,1],contype=0,conaffinity=0,mass=.02)
    node(tool,'site',name=name+'_tcp',size=.002,rgba=[0,0,0,0])
    for eye,x in [('L',.15),('R',.222)]:
        node(frame,'camera',name=f'{name}_{eye}',pos=[x,.008,.56],
             xyaxes=[1,0,0,0,1,0],fovy=35)
    if st['stage_at_start']:
        focus = np.asarray(st['stack_base_m']) + [0,0,1.8*st['cube_height_m']]
        camera(frame,name+'_stack',focus + np.array([.105,-.26,.105]),focus,fovy=34)
    camera(frame,name+'_close',[.93,-.99,.65],[.21,.012,.135],fovy=37)
    camera(frame,name+'_exit',[.99,-.51,.21],[.51,.012,-.12],fovy=39)
    half = st['cube_height_m'] / 2
    for i,slot in enumerate(st['slots_m']):
        ident = f'{name}_{i}'
        xy = np.array(slot[:2])+rng.uniform(-.004,.004,2)
        center = rotation.apply([*xy,deck_z+half+.0005])+origin
        block = node(world,'body',name=ident,pos=center,quat=quat(
            rotation*Rotation.from_euler('z',rng.uniform(-.14,.14))))
        node(block,'freejoint',name=ident+'_free')
        box(block,ident+'_block',[0,0,0],[half]*3,(.105,.085,.065),
            mass=.017,friction=[.34,.001,.0001])
        node(equality,'weld',name=ident+'_seal',body1=name+'_tool',body2=ident,
             active='false',solref=[.008,1])


def build_scene(course,seed):
    root = ET.Element('mujoco',model='Lab 7 vacuum collection')
    node(root,'compiler',angle='radian',autolimits='true')
    node(root,'option',timestep=.005,integrator='implicitfast',iterations=40,gravity=[0,0,-9.81])
    visual = node(root,'visual')
    node(visual,'global',offwidth=800,offheight=600)
    node(visual,'headlight',ambient=[.50,.50,.50],diffuse=[.48,.48,.48],specular=[.08,.08,.08])
    node(visual,'map',znear=.003,zfar=12)
    default = node(root,'default')
    node(default,'geom',solref=[.012,1],solimp=[.95,.99,.001],condim=3)
    world = node(root,'worldbody')
    act,equality = node(root,'actuator'),node(root,'equality')
    xmin,ymin,xmax,ymax = course.bounds
    mid = (course.bounds[:2]+course.bounds[2:])/2
    node(world,'light',pos=[*mid,5.0],dir=[.1,.1,-1],diffuse=[.65,.65,.61],castshadow='false')
    node(world,'geom',type='plane',name='floor',size=[0,0,.1],rgba=[.79,.80,.76,1])
    # The boundary stripe and finish mark are render-only.
    for i,wall in enumerate(course.walls):
        lo,hi=wall[:2],wall[2:]
        h = course.map.get('wall_height_m',.20)/2
        color = (.34,.45,.45)
        if 'wall_colors' in course.map:
            hexcolor = course.map['wall_colors'][i]
            color = tuple(int(hexcolor[j:j+2], 16)/255 for j in (1,3,5))
        box(world,f'wall{i}',np.r_[(lo+hi)/2,h],np.r_[(hi-lo)/2,h],color)
    for i,(a,b) in enumerate([([xmin,ymin],[xmax,ymin]),([xmax,ymin],[xmax,ymax]),
                              ([xmax,ymax],[xmin,ymax]),([xmin,ymax],[xmin,ymin])]):
        node(world,'geom',type='capsule',fromto=[*a,.003,*b,.003],size=.009,
             contype=0,conaffinity=0,rgba=[.28,.42,.40,1])
    a,b = course.line
    edge=b-a
    marking=node(world,'body',pos=np.r_[(a+b)/2,.004],
                 quat=quat(Rotation.from_euler('z',math.atan2(edge[1],edge[0]))))
    width=np.linalg.norm(edge)/12
    for k in range(12):
        shade=.91 if k%2 else .17
        box(marking,f'finish{k}',[(k-5.5)*width,0,0],[width/2,.033,.002],
            [shade]*3,contype=0,conaffinity=0)
    base=node(world,'body',name='cart',pos=[0,0,0])
    for j,axis in enumerate(([1,0,0],[0,1,0],[0,0,1])):
        node(base,'joint',name=f'cart{j}',type='slide' if j<2 else 'hinge',axis=axis,damping=.2)
        node(act,'velocity',name=f'v{j}',joint=f'cart{j}',kv=80 if j<2 else 5)
    node(base,'geom',type='cylinder',name='chassis',pos=[0,0,.048],size=[.167,.045],
         rgba=[.18,.23,.24,1],mass=2.6)
    box(base,'tray',[0,0,BIN_FLOOR-.006],[*BIN_HALF,.006],(.91,.61,.23),mass=.22)
    for i,(x,y,dx,dy) in enumerate([(BIN_HALF[0],0,.005,BIN_HALF[1]),
                                    (-BIN_HALF[0],0,.005,BIN_HALF[1]),
                                    (0,BIN_HALF[1],BIN_HALF[0],.005),
                                    (0,-BIN_HALF[1],BIN_HALF[0],.005)]):
        box(base,f'bin_wall{i}',[x,y,BIN_FLOOR+.042],[dx,dy,.045],(.80,.46,.14),mass=.035)
    box(base,'front_mark',[.149,0,.092],[.012,.026,.006],(.94,.84,.63),contype=0,conaffinity=0)
    if not course.base_only:
        rng=np.random.default_rng(seed)
        for i,(name,st) in enumerate(course.stations.items()):
            make_station(world,act,equality,st,name,i,rng)
    return ET.tostring(root,encoding='unicode')
