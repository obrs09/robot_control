"""Draw recorded positions from a Lab 7 trace. No physics stepping, ROS, GPU or network."""
from bisect import bisect_right
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation
import yaml


PROJECT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('which', choices=['all','Full_Run','A_Handoff','Corners','preview'])
parser.add_argument('--run',type=Path,default=PROJECT/'results/seed_29')
parser.add_argument('--baseline',type=Path,help='V1 result directory for the same cube seed')
parser.add_argument('--out',type=Path,default=PROJECT/'gifs')
args = parser.parse_args()
RUN, OUT = args.run, args.out
for directory in ['sim', 'src/lab6_fk/scripts', 'src/lab6_pick_place', 'src/lab7_competition']:
    sys.path.insert(0, str(PROJECT / directory))
from lite6_fk import DH_ROWS, standard_dh_matrix
from scene import arm_frame, build_scene
from lab7_competition.course import Course

PAPER = '#f5f4ee'
PANEL = '#fffcf5'
INK = '#192e32'
MID = '#4c6364'
LINE = '#d4dcd5'
TEAL = '#087b72'
ACCENT = {'a':'#167a6d', 'b':'#a85231', 'c':'#476ca0'}
WOOD = ['#c98a54', '#e5b97c', '#a96c49', '#dba16a']
WHITE = '#ffffff'
W, H = 900, 540
FONTS = {}
def write(draw, xy, words, size=16, color=INK, bold=False, anchor='lt', mono=False):
    kind = 'consolab' if mono and bold else 'consola' if mono else 'segoeuib' if bold else 'segoeui'
    key = (kind, size)
    if key not in FONTS:
        alt = ('DejaVuSansMono' if mono else 'DejaVuSans')+('-Bold' if bold else '')+'.ttf'
        try:
            FONTS[key] = ImageFont.truetype(str(Path('C:/Windows/Fonts') / (kind+'.ttf')),size)
        except OSError:
            FONTS[key] = ImageFont.truetype(alt,size)
    draw.text(xy, str(words), fill=color, font=FONTS[key], anchor=anchor)

def clock(seconds):
    cents = round(max(0,seconds)*100)
    return f'{cents//6000:02}:{cents//100%60:02}.{cents%100:02}'

def line(draw, coords, fill=LINE, width=1):
    draw.line(coords, fill=fill, width=width)

def base_frame(title, t, speed):
    im = Image.new('RGB', (W,H), PAPER)
    d = ImageDraw.Draw(im)
    write(d,(26,15),title,28,bold=True)
    write(d,(874,15),clock(t),27,TEAL,True,'rt',True)
    write(d,(874,49),f'Mission time   /   {speed}x replay',13,MID,False,'rt')
    line(d,(26,69,874,69))
    return im,d

def foot(d, text):
    line(d,(26,494,874,494))
    write(d,(26,506),text,14,MID)
    write(d,(874,506),f"{result['engine']}   /   Seed {result['seed']}",14,MID,False,'rt')

def get_json(f):
    return json.loads((RUN/f).read_bytes())

result=get_json('result.json'); events=get_json('events.json'); steps=get_json('arm_steps.json')
if result.get('base_only'):
    raise SystemExit(f'For a base-only overview run: python3 sim/replay.py --run "{RUN}"')
course = Course(RUN/'course.yaml')
with np.load(RUN/'trace.npz',allow_pickle=False) as f:
    trace={k:f[k] for k in f.files}
times, qpos=trace['time'],trace['qpos']
names=list(trace['arm_order'])
start=next(e['t'] for e in events if e['event']=='WAIT_BASE')
finish=next(e for e in events if e['event']=='crossed_finish_line')
assert list(course.stations)==names==['a','b','c'] and qpos.shape[1]==3+len(names)*(6+7*4)
assert abs((finish['t']-start)-result['measured_s'])<1e-6 and int(trace['cargo'][-1])==len(result['cargo_at_end'])==12
assert hashlib.sha256((RUN/'course.yaml').read_bytes()).hexdigest()==result['course_sha256']
assert result['status']=='FINISHED' and result['penalty_s']==0 and not result['wall_contacts']

def frame_at(t):
    j=int(np.searchsorted(times,t))
    if j==len(times) or (j and abs(t-times[j-1])<abs(times[j]-t)):
        j-=1
    return j

def dates(event, station=None):
    return [e['t'] for e in events if e['event']==event and (station is None or e.get('station')==station)]

staged={k:dates('staged',k) for k in names}
received={k:dates('received',k) for k in names}
targets=[e for e in events if e['event']=='target' and e['station']=='a']
dock_a=next(e['t'] for e in events if e['event']=='docked' and e['station']=='a')
cutover=next((e for e in events if e['event']=='stage_cutover' and e['station']=='a'),None)
redirect=next((e for e in steps if e['step']=='divert_to_chute' and e['station']=='a'),None)
assert received['a'] and dock_a < received['a'][0]
route_steps=[e for e in events if e['event']=='route_step_start']
checks=[e for e in events if e['event']=='route_tag_confirmed']
geometry=yaml.safe_load((PROJECT/'maze_model/map_geometry.yaml').read_bytes())
stock_walls = geometry['map']['walls']==[v.tolist() for v in course.walls]
wall_colors = course.map.get('wall_colors', ['#677e7b'] * len(course.walls))

def mapxy(xy):
    xmin,ymin,xmax,ymax=course.bounds
    scale = min(437/(xmax-xmin),371/(ymax-ymin))
    return (260+(xy[0]-(xmin+xmax)/2)*scale, 282-(xy[1]-(ymin+ymax)/2)*scale)

map_bg=Image.new('RGB',(470,405),'#e8ebe2')
md=ImageDraw.Draw(map_bg)
def mlocal(xy):
    x,y=mapxy(xy)
    return x-26,y-81
if stock_walls:
    md.polygon([mlocal(v) for v in geometry['walkable_inner_boundary_xy_m']],fill='#fffaf0')
for (x1,y1,x2,y2),col in zip(course.walls,wall_colors):
    md.rectangle([mlocal((x1,y2)),mlocal((x2,y1))],fill=col)
finish_a,finish_b=[np.asarray(mlocal(x)) for x in course.line]
for j in range(10):
    u=finish_a+(finish_b-finish_a)*j/10
    v=finish_a+(finish_b-finish_a)*(j+1)/10
    md.line([tuple(u),tuple(v)],width=4,fill=INK if j%2==0 else WHITE)
fx,fy=finish_b
write(md,(fx+9,fy-3),'Finish',13,INK,True)
p0=mlocal(course.start[:2]);line(md,(p0[0]-6,p0[1]-6,p0[0]+6,p0[1]+6),MID,2);line(md,(p0[0]+6,p0[1]-6,p0[0]-6,p0[1]+6),MID,2)
for name,st in course.stations.items():
    x,y=mlocal(st['dock_pose'][:2]); off={'a':(17,-11),'b':(-28,8),'c':(-13,28)}[name]
    md.ellipse((x-5,y-5,x+5,y+5),outline=ACCENT[name],width=2)
    write(md,(x+off[0],y+off[1]),name.upper(),19,ACCENT[name],True,'mm')
bar=mlocal((course.bounds[0]+1,0))[0]-mlocal((course.bounds[0],0))[0]
line(md,(16,390,16+bar,390),MID,2)
write(md,(18,373),'1 m',12,MID)

def overview(t):
    i=frame_at(t);t=float(times[i]);elapsed=min(t,finish['t'])-start
    im,d=base_frame('Race v2   /   Full run',elapsed,20)
    im.paste(map_bg,(26,81))
    points=[mapxy(v) for v in qpos[:i+1:7,:2]]+[mapxy(qpos[i,:2])]
    if len(points)>1: d.line(points,fill=TEAL,width=3)
    x,y=points[-1]; yaw=float(qpos[i,2]); radius=14
    d.ellipse((x-radius,y-radius,x+radius,y+radius),fill='#f5bd54',outline=INK,width=2)
    line(d,(x,y,x+11*math.cos(yaw),y-11*math.sin(yaw)),INK,3)
    x=516
    write(d,(x,92),'IN THE VEHICLE',13,MID,True)
    write(d,(x,114),f"{int(trace['cargo'][i])} / 12",45,INK,True)
    phase=str(trace['phase'][i]);station=str(trace['station'][i]).upper()
    if t>=finish['t']-1e-7: desc='Finish crossed'
    elif phase=='WAIT_STAGE': desc=f'{station} docked, arm switching'
    elif phase in ('ACQUIRE','RECEIPT','TRANSFER'): desc=f'Loading at station {station}'
    elif phase=='SETTLE': desc='Settling at '+(station or 'the finish')
    else:
        op=next((e for e in reversed(route_steps) if e['t']<=t+1e-7),{})
        action,val=op.get('command'),op.get('value')
        if action=='drive_path': desc='Follow the checked waypoints'
        elif action=='forward_m': desc=f'Drive {val:.2f} m'
        elif action=='turn_deg': desc=f"Turn {'left' if val>0 else 'right'} {abs(val):g}°"
        elif action=='wait_tag': desc=f'Check AprilTag {val}'
        else: desc='Drive to '+(f'station {station}' if station else 'the finish')
    write(d,(x,181),desc,20,TEAL,True)
    line(d,(x,222,872,222))
    write(d,(x,241),'Station',14,MID);write(d,(620,241),'Staged',14,MID);write(d,(754,241),'Received',14,MID)
    for row,k in enumerate(names):
        cy=280+37*row
        write(d,(x+6,cy),k.upper(),19,ACCENT[k],True,'lm')
        for col,series in [(622,staged),(754,received)]:
            count=bisect_right(series[k],t+1e-7)
            for b in range(4):
                xx=col+17*b
                d.rounded_rectangle((xx,cy-6,xx+13,cy+6),radius=2,fill=ACCENT[k] if b<count else LINE)
    line(d,(x,377,872,377))
    write(d,(x,395),'AprilTag checks',14,MID)
    tags=[str(e['tag']) for e in checks if e['t']<=t+1e-7]
    write(d,(x,419),'   '.join(tags) or 'Waiting',20,INK,True)
    if t>=finish['t']-1e-7: write(d,(872,453),f"Crossing   {clock(result['measured_s'])}",17,TEAL,True,'rt')
    foot(d,'Recorded chassis path, cargo and station confirmations')
    return im

# Use the geometry in the simulator and the six recorded joint angles at each station.
world=ET.fromstring(build_scene(course,result['seed'])).find('worldbody')
joint_spec=[(j.attrib['name'],j.attrib.get('type','hinge')) for j in world.iter() if j.tag in ('joint','freejoint')]
expected=['cart0','cart1','cart2']+[q for k in names for q in [*[f'{k}_j{j}' for j in range(6)],*[f'{k}_{j}_free' for j in range(4)]]]
assert [name for name,_ in joint_spec]==expected
I=np.eye(3)
corners=np.array([[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]])
faces=[([4,5,6,7],[0,0,1]),([0,3,2,1],[0,0,-1]),([1,2,6,5],[1,0,0]),([0,4,7,3],[-1,0,0]),([2,3,7,6],[0,1,0]),([0,1,5,4],[0,-1,0])]

def color(c, factor):
    if isinstance(c,str):
        c=[int(c[k:k+2],16) for k in (1,3,5)]
    return tuple(max(0,min(255,round(x*factor))) for x in c)

class Camera:
    def __init__(self,size,center,scale,eye):
        self.w,self.h=size
        self.eye=np.array(eye,dtype=float);self.eye/=np.linalg.norm(self.eye)
        right=np.cross([0,0,1],self.eye);right/=np.linalg.norm(right)
        self.axes=np.array([right,np.cross(self.eye,right),self.eye])
        self.center=np.asarray(center);self.scale=scale
    def project(self,pts):
        v=(np.asarray(pts)-self.center)@self.axes.T
        return v*[self.scale,-self.scale,1]+[self.w/2,self.h/2,0]

class Scene:
    def __init__(self,cam):
        self.cam=cam;self.draws=[]
    def polygon(self,verts,fill,outline=None):
        pts=self.cam.project(verts)
        self.draws.append((float(pts[:,2].mean()),'poly',[(round(x),round(y)) for x,y in pts[:,:2]],fill,outline))
    def box(self,center,size,rgb,rot=I):
        verts=(corners*np.array(size))@rot.T+center
        for ids,normal in faces:
            n=rot@normal
            if n@self.cam.eye<=0: continue
            self.polygon(verts[ids],color(rgb,.83+.15*n[2]-.12*n[1]+.07*n[0]))
    def rod(self,a,b,radius,rgb):
        v=self.cam.project([a,b])
        xy=[(round(x),round(y)) for x,y in v[:,:2]]
        width=max(2,round(radius*self.cam.scale*2))
        self.draws.append((float(v[:,2].mean()),'rod',xy,rgb,width))
    def joint(self,xyz,radius,rgb):
        x,y,z=self.cam.project(xyz);r=radius*self.cam.scale
        self.draws.append((float(z),'joint',(round(x-r),round(y-r),round(x+r),round(y+r)),rgb,None))
    def render(self):
        im=Image.new('RGB',(self.cam.w,self.cam.h),'#e9eeea');d=ImageDraw.Draw(im)
        for _,kind,points,fill,extra in sorted(self.draws,key=lambda c:c[0]):
            if kind=='poly':d.polygon(points,fill=fill,outline=extra)
            elif kind=='joint':d.ellipse(points,fill=fill)
            else:d.line(points,fill=fill,width=extra)
        return im

def vec(e,k,default='0 0 0'):
    return np.fromstring(e.get(k,default),sep=' ')
def mat(q):
    return Rotation.from_quat(np.asarray(q)[[1,2,3,0]]).as_matrix()

def fixed_boxes(name):
    frame=world.find(f"body[@name='{name}_fixture']")
    data=[]
    for geom in frame.findall('geom'):
        if geom.get('type')=='box':
            shade='#c7bca9' if geom.get('name','').endswith('_deck') else '#748380'
            data.append((vec(geom,'pos'),vec(geom,'size'),shade,I))
    ramp=next(b for b in frame.findall('body') if b.find(f"geom[@name='{name}_chute']") is not None)
    R=mat(vec(ramp,'quat'));off=vec(ramp,'pos')
    for geom in ramp.findall('geom'):
        size=vec(geom,'size');pos=vec(geom,'pos')
        shade='#afc7c6' if geom.get('name','').endswith('_chute') else '#718f90'
        # Depth-sort separate sections of the long ramp together with the moving cubes.
        n=12;half=size[0]/n
        for seg in range(n):
            part=pos+[(-n+1+2*seg)*half,0,0]
            data.append((R@part+off,[half+.00016,*size[1:]],shade,R))
    return data

fixed={k:fixed_boxes(k) for k in names}
frames={k:arm_frame(course.stations[k]) for k in names}
cart=world.find("body[@name='cart']")
cart_boxes=[(vec(g,'pos'),vec(g,'size'),'#d3994f' if g.get('name')=='tray' else '#bd864b') for g in cart.findall('geom') if g.get('type')=='box']

def station_state(i,k):
    j=names.index(k);q=qpos[i];base=3+34*j
    H=np.eye(4);p=[H[:3,3].copy()]
    for ang,(deg,d,alpha,a) in zip(q[base:base+6],DH_ROWS):
        H=H@standard_dh_matrix(float(ang)+math.radians(deg),d,math.radians(alpha),a)
        p.append(H[:3,3].copy())
    origin,rr=frames[k];inv=rr.inv().as_matrix()
    cubes=[]
    for number,block in enumerate(q[base+6:base+34].reshape(4,7)):
        cubes.append((inv@(block[:3]-origin),inv@mat(block[3:]),number))
    cart_pos=inv@(np.r_[q[:2],0]-origin)
    cart_rotation=inv@Rotation.from_euler('z',q[2]).as_matrix()
    return np.array(p),cubes,cart_pos,cart_rotation

def station_scene(k,state,cam):
    s=Scene(cam)
    pts,cubes,cart_pos,cart_rotation=state
    for pos,size,col,rotation in fixed[k]:s.box(pos,size,col,rotation)
    if np.linalg.norm(cart_pos[:2]-cam.center[:2])<1.0:
        for pos,size,shade in cart_boxes:s.box(cart_rotation@pos+cart_pos,size,shade,cart_rotation)
        angles=np.linspace(0,2*np.pi,29)[:-1]
        circle=np.c_[.167*np.cos(angles),.167*np.sin(angles),np.full(len(angles),.093)]
        upper=circle@cart_rotation.T+cart_pos
        lower=upper-np.array([0,0,.09])
        for j in range(len(upper)):
            z=(j+1)%len(upper)
            s.polygon([upper[j],upper[z],lower[z],lower[j]],'#425555')
        s.polygon(upper,'#637472')
    for j,(a,b) in enumerate(zip(pts[:-1],pts[1:])):
        if np.linalg.norm(a-b)>.001:
            # Keep occlusion local when a link passes the front edge of a cube.
            for aa,bb in zip(np.linspace(a,b,4)[:-1],np.linspace(a,b,4)[1:]):
                s.rod(aa,bb,.018 if j<4 else .009,ACCENT[k] if j in (1,3) else '#b5c4c6')
        if j<5:s.joint(a,.023 if j<3 else .015,'#40565a')
    s.joint(pts[-1],.010,'#183e3e')
    half=course.stations[k]['cube_height_m']/2
    for pos,rotation,num in cubes:s.box(pos,np.full(3,half),WOOD[num],rotation)
    return s.render()

assert max(np.linalg.norm(station_state(0,k)[0][-1]-course.stations[k]['observation_tcp_m']) for k in names)<.002
pickup_cam = Camera((415,265),(.222,.012,.094),900,(.23,-1,.6))
chute_cam = Camera((415,265),(.494,.003,-.112),620,(.29,-1,.45))

def handoff(t):
    i = frame_at(t)
    t = float(times[i])
    im,d = base_frame('Race v2   /   A switches to loading',t-start,6)
    state = station_state(i,'a')
    write(d,(26,87),'Work surface and suction cup',19,INK,True)
    write(d,(460,87),'Chute and vehicle tray',19,INK,True)
    im.paste(station_scene('a',state,pickup_cam),(26,119))
    im.paste(station_scene('a',state,chute_cam),(460,119))
    latest = next((e for e in reversed(targets) if e['t']<=t+1e-7),None)
    loaded = bisect_right(received['a'],t+1e-7)
    if loaded == 4:
        action = 'All four A blocks received'
    elif latest and latest['source']=='stack_memory':
        action = f"Pick remembered stack layer {latest['layer']}"
    elif latest:
        action = 'Pick from the table and deliver directly'
    elif redirect and t >= redirect['t']:
        action = 'Carry the held block directly to the chute'
    elif cutover and t >= cutover['t']:
        action = 'Vehicle parked. Switch at the next travel-height waypoint'
    elif t >= dock_a:
        action = 'Vehicle parked at A'
    else:
        action = 'Stack beside the chute while the vehicle travels'
    write(d,(26,399),action,21,TEAL,True)
    write(d,(26,447),f"Staged at A    {bisect_right(staged['a'],t+1e-7)}",17,MID)
    write(d,(270,447),f"Vacuum    {'attached' if trace['arm_held'][i,names.index('a')] else 'free'}",17,MID)
    write(d,(640,447),f"Received    {loaded} / 4",18,INK,True)
    foot(d,'Recorded observer views of the work surface, chute and vehicle tray')
    return im

def corner_data():
    baseline = args.baseline or RUN.parent/f"v1_seed_{result['seed']}"
    if not (baseline/'result.json').is_file():
        raise SystemExit('Corners needs a v1 result for the same seed. Pass --baseline DIR.')
    old_result = json.loads((baseline/'result.json').read_bytes())
    old_course = Course(baseline/'course.yaml')
    old_events = json.loads((baseline/'events.json').read_bytes())
    assert old_result['seed']==result['seed'] and old_result['status']=='FINISHED'
    assert old_course.map['walls']==course.map['walls']
    with np.load(baseline/'trace.npz',allow_pickle=False) as old:
        old_t,old_q = old['time'],old['qpos'][:,:3]
    first = old_course.route.legs[0]
    j = next(j for j,s in enumerate(first) if s.kind=='turn_deg')
    centre = first[j].start[:2]
    in_dir = (centre-first[j-1].start[:2])/first[j-1].value
    out_dir = (first[j+1].end[:2]-centre)/first[j+1].value
    def clip(t,q,ev):
        end = next(e['t'] for e in ev if e['event']=='docked' and e['station']=='a')
        t,q = t[t<end],q[t<end]
        def crossing(vec,threshold):
            pos = (q[:,:2]-centre)@vec
            k = next(k for k in range(1,len(pos)) if pos[k-1]<threshold<=pos[k])
            return t[k-1]+(t[k]-t[k-1])*(threshold-pos[k-1])/(pos[k]-pos[k-1])
        return t,q,crossing(in_dir,-.42),crossing(out_dir,.42)
    return centre,in_dir,out_dir,clip(old_t,old_q,old_events),clip(times,qpos[:,:3],events)

def corner_frame(elapsed):
    centre,in_dir,out_dir,old,new = turns
    im=Image.new('RGB',(W,H),PAPER)
    d=ImageDraw.Draw(im)
    write(d,(26,18),'First cross-aisle turn',28,INK,True)
    write(d,(874,24),'Clocks aligned at entry   /   1x replay',16,MID,False,'rt')
    line(d,(26,69,874,69))
    for left,title,clip,shade in [(26,'Race v1',old,'#9b6448'),(464,'Race v2',new,TEAL)]:
        t,q,begin,end=clip
        stamp = min(begin+elapsed,end)
        write(d,(left,86),title,20,shade,True)
        write(d,(left+400,86),f'{stamp-begin:.2f} s',20,INK,True,'rt',True)
        canvas=Image.new('RGB',(410,315),'#fffaf0')
        cd=ImageDraw.Draw(canvas)
        focus = centre+.10*(out_dir-in_dir)
        scale = 290
        def project(xy):
            return tuple(float(x) for x in ((xy-focus)*[scale,-scale]+[205,157]))
        for (x1,y1,x2,y2),color_wall in zip(course.walls,wall_colors):
            cd.rectangle([project(np.array([x1,y2])),project(np.array([x2,y1]))],fill=color_wall)
        cd.line([project(centre-.42*in_dir),project(centre),project(centre+.42*out_dir)],fill='#b5bab1',width=2)
        if title=='Race v2':
            path=next(s for s in course.route.legs[0] if s.kind=='drive_path')
            cd.line([project(np.array(p)) for p in path.value['points']],fill='#8bbab0',width=2)
        idx = (t>=begin)&(t<=stamp)
        x,y = [np.interp(stamp,t,q[:,n]) for n in (0,1)]
        yaw = np.interp(stamp,t,np.unwrap(q[:,2]))
        cx,cy = project(np.array([x,y]))
        pts = [project(p) for p in q[idx,:2]]+[(cx,cy)]
        if len(pts)>1:
            cd.line(pts,fill=shade,width=4)
        radius = .167*scale
        cd.ellipse((cx-radius,cy-radius,cx+radius,cy+radius),outline=shade,width=3)
        cd.ellipse((cx-3,cy-3,cx+3,cy+3),fill=shade)
        cd.line([cx,cy,cx+radius*math.cos(yaw),cy-radius*math.sin(yaw)],fill=shade,width=2)
        im.paste(canvas,(left,120))
        write(d,(left,450),f'Section time    {end-begin:.2f} s',18,shade,True)
    foot(d,'Same 0.42 m entry and exit gates; circles show the chassis to scale')
    return im

def frame_times(a,b,stride):
    return np.r_[np.arange(a,b-.00001,stride),b]

specs = {'Full_Run':(overview,frame_times(times[0],times[-1],2.),100),
         'A_Handoff':(handoff,frame_times(max(start,dock_a-13),received['a'][-1]+.2,.48),80)}
if args.which in ('all','Corners','preview'):
    turns=corner_data()
    longest=max(c[3]-c[2] for c in turns[3:])
    specs['Corners']=(corner_frame,frame_times(0,longest,.08),80)

def render_one(name):
    func,values,ms = specs[name]
    samples=np.linspace(0,len(values)-1,15).astype(int)
    strip=Image.new('RGB',(300,180*len(samples)))
    for row,index in enumerate(samples):
        strip.paste(func(values[index]).resize((300,180),Image.Resampling.BOX),(0,row*180))
    palette=strip.quantize(colors=256)
    frames=[func(t).quantize(palette=palette,dither=Image.Dither.NONE) for t in values]
    durations=[ms]*len(frames)
    durations[-1]+=1400
    file=OUT/f'Race_v2_{name}.gif'
    frames[0].save(file,save_all=True,append_images=frames[1:],duration=durations,loop=0,optimize=False,disposal=1)
    print(file.name,len(frames),file.stat().st_size,flush=True)

if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    if args.which=='preview':
        for name,when in [('Full_Run',dock_a),('A_Handoff',redirect['t']+3 if redirect else dock_a),('Corners',1.9)]:
            specs[name][0](when).save(OUT/(name+'.png'))
    else:
        for name in specs if args.which=='all' else [args.which]:
            render_one(name)
