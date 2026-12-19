"""Offline GIF of the scene, synchronized base camera and independently measured lap."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from xml.etree import ElementTree
import cv2
import numpy as np
from PIL import Image,ImageDraw
from graphics import INK,MUTED,NAVY,PAPER,TEAL,AMBER,WHITE,LINE,card,dot,panel_label,txt
from lighting_base_camera.render import encode
from lighting_evaluation.processes import atomic_json

STAGE=Path(__file__).resolve().parents[1]
SIZE=(1000,620)
PHASE={'idle':'底盘相机识别正面标签','entry':'记住目标位置，驶入设定半径','align':'转向圆弧切线，灯头保持对准',
       'orbit':'依靠地图定位绕行，灯头指向记忆目标','face':'完整绕行后停车，车头转向标签',
       'reacquire':'回到标签正面，采集新的视觉定位','settle':'用新的标签观测校正目标位置','complete':'完成一圈并校正，底盘保持停车'}


def measured_angles(rows,center):
    angles=[]; previous=None; progress=0.
    for row in rows:
        if row['phase'] in ('orbit','face') and 'x' in row:
            angle=math.atan2(row['y']-center[1],row['x']-center[0])
            if previous is not None: progress+=math.atan2(math.sin(angle-previous),math.cos(angle-previous))
            previous=angle
        angles.append(math.degrees(progress))
    return angles


def scene_projection():
    model=ElementTree.parse(STAGE/'worlds/room.sdf').find(".//model[@name='recording_camera']")
    x,y,z,_,pitch,yaw=np.fromstring(model.findtext('pose'),sep=' ')
    camera=model.find('.//camera')
    w=int(camera.findtext('image/width')); h=int(camera.findtext('image/height'))
    f=w/(2*math.tan(float(camera.findtext('horizontal_fov'))/2))
    forward=np.array([math.cos(yaw)*math.cos(pitch),math.sin(yaw)*math.cos(pitch),-math.sin(pitch)])
    left=np.array([-math.sin(yaw), math.cos(yaw),0.])
    return np.array([x,y,z]),np.array([left,np.cross(forward,left),forward]),(w/2,h/2,f)


def plot_map(d,rows,i,center):
    cx,cy,scale=768,295,72.
    def p(x,y): return cx+(x-center[0])*scale,cy-(y-center[1])*scale
    d.rounded_rectangle((566,133,963,462),radius=7,fill='#e9f1ed')
    for x in range(-2,3):
        d.line((cx+x*scale,141,cx+x*scale,456),fill='#d6e1dc')
        d.line((571,cy+x*scale,958,cy+x*scale),fill='#d6e1dc')
    d.ellipse((cx-2*scale,cy-2*scale,cx+2*scale,cy+2*scale),outline='#b4c8be',width=2)
    path=[p(r['x'],r['y']) for r in rows[:i+1] if 'x' in r]
    if not path: return
    if len(path)>1: d.line(path,fill=TEAL,width=3)
    x,y=path[-1]; yaw=rows[i].get('yaw',0)
    if 'light_origin_world' in rows[i]:
        origin=np.array(rows[i]['light_origin_world']); axis=np.array(rows[i]['light_axis_world'])
        hit=origin+np.linalg.norm(center-origin)*axis
        d.line([p(*origin[:2]),p(*hit[:2])],fill='#ca8929',width=2)
    d.line((cx,cy-9,cx,cy+9),fill=INK,width=4)
    d.line((cx-5,cy-6,cx-5,cy+6),fill=INK,width=2)
    d.polygon([(x+n*math.cos(a),y-n*math.sin(a)) for n,a in [(10,yaw),(6,yaw+2.4),(6,yaw-2.4)]],fill=TEAL)
    dot(d,path[0],3,WHITE,TEAL)


def camera_image(canvas,picture,box):
    x,y,x2,y2=box
    scale=max((x2-x)/picture.width,(y2-y)/picture.height)
    size=(round(picture.width*scale),round(picture.height*scale))
    left,top=(size[0]-x2+x)//2,(size[1]-y2+y)//2
    crop=picture.resize(size,Image.LANCZOS).crop((left,top,left+x2-x,top+y2-y))
    canvas.paste(crop,(x,y))
    return x-left,y-top,scale


def draw(rows,i,pictures,center,angles,projection):
    r=rows[i]; im=Image.new('RGB',SIZE,PAPER); d=ImageDraw.Draw(im)
    d.rounded_rectangle((24,16,101,75),radius=9,fill=NAVY)
    txt(d,(62,33),'STAGE',13,'#b9d3ca','mono','mm'); txt(d,(62,56),'07B',26,WHITE,'mono','mm')
    txt(d,(117,31),'MOBILE LIGHTING ROBOT   /   SINGLE-TAG ORBIT',14,TEAL,'mono')
    txt(d,(116,61),'单面标签 · 记忆定位与 360° 照明绕行',27,INK,'bold')
    txt(d,(975,50),'底盘相机备选模式',16,TEAL,'bold','rm')
    card(d,(24,90,538,478)); card(d,(548,90,976,478))
    panel_label(d,40,111,'Gazebo 场景' + ('  ·  金线为实测灯轴' if 'light_axis_world' in r else '实录'))
    x,y,scale=camera_image(im,pictures['scene'],(40,133,522,348))
    if 'light_origin_world' in r:
        origin=np.array(r['light_origin_world']); axis=np.array(r['light_axis_world'])
        tip=origin+np.linalg.norm(center-origin)*axis
        eye,basis,(cx,cy,f)=projection
        def project(pt):
            l,u,z=basis@(pt-eye)
            return (x+scale*(cx-f*l/z),y+scale*(cy-f*u/z))
        d.line([project(origin),project(tip)],fill='#b07719',width=3)
        d.line([project(origin),project(tip)],fill='#ffe273',width=1)
    camera_image(im,pictures['base'],(40,363,188,464))
    camera_image(im,pictures['head'],(213,363,361,464))
    txt(d,(380,389),'底盘 / 灯头',16,INK,'bold'); txt(d,(379,421),'同步相机画面',15,MUTED)
    panel_label(d,566,111,'俯视轨迹  ·  仿真真值')
    plot_map(d,rows,i,center)
    txt(d,(571,448),'实线为行驶轨迹',14,MUTED)
    corr=r.get('correction_m')
    fields=[('实测绕行角度',f'{angles[i]:.1f}°',TEAL),('底盘相机','标签可见' if r['base_visible'] else '标签不可见',TEAL if r['base_visible'] else AMBER),
            ('真值指向误差',f"{r['beam_deg']:.2f}°" if 'beam_deg' in r else '—',INK),
            ('回程校正量',f'{corr*100:.2f} cm' if corr is not None else '待重观测',INK)]
    for j,(k,v,col) in enumerate(fields):
        x=26+j*242; txt(d,(x,501),k,15,MUTED); txt(d,(x,531),v,22,col,'bold')
    d.line((25,554,974,554),fill=LINE)
    txt(d,(25,577),PHASE.get(r['phase'],'等待状态'),22,INK,'bold')
    txt(d,(974,577),f"SIM  +{r['sim_s']-rows[0]['sim_s']:05.1f} s",18,TEAL,'mono','rm')
    end=25+round(949*(r['sim_s']-rows[0]['sim_s'])/(rows[-1]['sim_s']-rows[0]['sim_s']))
    d.rectangle((25,607,974,611),fill=LINE); d.rectangle((25,607,end,611),fill=TEAL)
    return im


def render(out):
    out=Path(out); result=json.loads((out/'result.json').read_text())
    if not result['success'] or result['case']!='lap': raise ValueError('A passed full lap is required')
    rows=[json.loads(line) for line in (out/'samples.jsonl').read_text().splitlines()]
    stamps=np.array([r['sim_s'] for r in rows]); center=result['world_tag']
    if not np.all(np.diff(stamps)>0): raise ValueError('Nonmonotonic recording')
    selected=set(np.searchsorted(stamps,np.linspace(stamps[0],stamps[-1],145)))
    selected.update(i for i in range(1,len(rows)) if rows[i]['phase']!=rows[i-1]['phase'])
    angles=measured_angles(rows,center)
    projection=scene_projection()
    caps={name:cv2.VideoCapture(str(out/(name+'.avi'))) for name in ('scene','base','head')}; frames=[]
    try:
        if any(round(cap.get(cv2.CAP_PROP_FRAME_COUNT))!=len(rows) for cap in caps.values()): raise ValueError('Video length mismatch')
        for i in range(len(rows)):
            pics={}
            for name,cap in caps.items():
                if not cap.grab(): raise ValueError('Short source stream '+name)
                if i in selected:
                    ok,bgr=cap.retrieve()
                    if not ok: raise ValueError('Missing source pixels')
                    pics[name]=Image.fromarray(cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB))
            if i in selected: frames.append(draw(rows,i,pics,center,angles,projection))
    finally:
        for cap in caps.values(): cap.release()
    idx=sorted(selected)
    delays=[max(45,round(100*(stamps[b]-stamps[a])/4.6)*10) for a,b in zip(idx,idx[1:])]
    delays[0]+=350; delays.append(1700)
    for j,i in enumerate(idx[:-1]):
        if rows[i]['phase']!=rows[idx[j+1]]['phase'] and rows[i]['phase'] in ('reacquire','settle'): delays[j]+=450
    name='07B_full_orbit.gif'; path=out/name; tmp=out/(name+'.tmp')
    encode(frames,delays,tmp)
    with Image.open(tmp) as movie:
        if movie.n_frames!=len(frames) or movie.size!=SIZE or movie.info.get('loop')!=0: raise ValueError('Invalid GIF')
        sample=set(); seconds=0.
        for j in range(movie.n_frames):
            movie.seek(j); movie.load(); seconds+=movie.info['duration']/1000
            sample.add(movie.convert('RGB').crop((125,135,420,345)).resize((64,42),Image.BOX).tobytes())
        if len(sample)<40: raise ValueError('Scene image lacks motion')
    tmp.replace(path)
    dest=STAGE/'output'; dest.mkdir(exist_ok=True)
    published=dest/name; tmp=dest/(out.name+'.tmp'); tmp.write_bytes(path.read_bytes()); tmp.replace(published)
    atomic_json(out/'gif.json',dict(frames=len(frames),source_samples=len(rows),duration_s=round(seconds,2),
                sha256=hashlib.sha256(path.read_bytes()).hexdigest(),size=SIZE,file=name))
    print('Verified GIF',published,len(frames),'frames',round(seconds,2),'s',flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('run',type=Path); render(p.parse_args().run)
