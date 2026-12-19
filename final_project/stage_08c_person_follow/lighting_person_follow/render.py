"""Produce a separate measured RGB, scene and trajectory recording for each walking trial."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from graphics import INK,LINE,MUTED,NAVY,PAPER,TEAL,WHITE,card,fit_picture,panel_label,txt
from lighting_base_camera.render import encode
from lighting_dual_gimbal.render import CYAN,GOLD,geometry_overlay
from lighting_evaluation.processes import atomic_json
from lighting_memory_orbit.render import scene_projection
from lighting_person_detection.render import read_selected
from lighting_person_rgbd.render import GREEN,PINK,sample_marks
from .config import STAGE
from .walk import LEAD_S,ARC_S

SIZE=(1000,690)
CAMERA=(33,120,520,485)
SCENE=(545,120,963,330)
MAP=(546,388,963,592)
HUMAN='#ad5d28'
TITLES={'straight':'直线跟随','turn':'左转 90° 跟随'}


def map_tracks(rows):
    human=np.array([r['body_xy'] for r in rows])
    robot=np.array([r['base_xy'] for r in rows])
    all_points=np.vstack((human,robot)); lo=all_points.min(axis=0); hi=all_points.max(axis=0)
    center=(hi+lo)/2
    scale=min((MAP[2]-MAP[0]-40)/max(.5,hi[0]-lo[0]),(MAP[3]-MAP[1]-40)/max(1.2,hi[1]-lo[1]))
    def points(xy):
        origin=np.array([(MAP[0]+MAP[2])/2,(MAP[1]+MAP[3])/2])
        return list(map(tuple,origin+(xy-center)*[scale,-scale]))
    return points(human),points(robot),scale


def draw_paths(d,tracks,i):
    h,b,scale=tracks
    d.rounded_rectangle(MAP,radius=5,fill='#edf2ed')
    if i:
        d.line(h[:i+1],fill=HUMAN,width=4)
        d.line(b[:i+1],fill=TEAL,width=4)
    origin=np.asarray(h[i]); delta=np.asarray(b[i])-origin; length=np.linalg.norm(delta)
    if length>0:
        for start in np.arange(0,length,9):
            d.line((tuple(origin+delta*(start/length)),tuple(origin+delta*(min(start+4,length)/length))),
                   fill='#849993',width=1)
    for (x,y),color in [(h[i],HUMAN),(b[i],TEAL)]:
        d.ellipse((x-5,y-5,x+5,y+5),fill=color,outline=WHITE,width=2)
    x,y=MAP[0]+11,MAP[3]-10
    d.line((x,y,x+scale,y),fill=MUTED,width=2)
    txt(d,(x+scale/2,y-9),'1 m',12,MUTED,'mono','mm')


def frame(rows,i,pics,tracks,projection):
    r=rows[i]
    im=Image.new('RGB',SIZE,PAPER); d=ImageDraw.Draw(im)
    d.rounded_rectangle((23,15,99,68),radius=8,fill=NAVY)
    txt(d,(61,31),'STAGE',12,'#b8d8ce','mono','mm')
    txt(d,(61,52),'08C',26,WHITE,'mono','mm')
    txt(d,(116,29),'MOBILE LIGHTING ROBOT   /   RGB-D',14,TEAL,'mono')
    txt(d,(115,58),'移动人体跟随与照明',26,INK,'bold')
    txt(d,(974,46),TITLES[r['case']],23,TEAL,'bold','rm')
    card(d,(23,82,529,525))
    panel_label(d,34,102,'底盘云台相机 · 彩色实录')
    sample_marks(d,r,fit_picture(im,pics['camera'],CAMERA))
    txt(d,(35,505),'绿框  YOLO 人体',15,MUTED)
    txt(d,(235,505),'青圈  实测位置',15,TEAL)
    txt(d,(393,505),'粉十字  真值',15,'#a74669')
    card(d,(535,82,976,350))
    panel_label(d,546,102,'场景相机 · 青线为相机轴，金线为灯轴')
    pos=fit_picture(im,pics['scene'],SCENE,PAPER)
    axes={'camera_origin_world':r['camera_origin'],'camera_axis_world':r['camera_axis'],
          'light_origin_world':r['lamp_origin'],'light_axis_world':r['lamp_axis']}
    geometry_overlay(d,projection,pos,axes,np.array(r['truth_xyz']))
    card(d,(535,355,976,629)); panel_label(d,547,374,'实际地面轨迹')
    draw_paths(d,tracks,i)
    txt(d,(552,611),'棕色  人物',15,HUMAN,'bold')
    txt(d,(680,611),'青色  底盘',15,TEAL,'bold')
    txt(d,(961,611),f"实际间距 {r['distance_m']:.2f} m",16,INK,'bold','rm')
    card(d,(23,533,529,629))
    for j,(label,value,unit) in enumerate([('跟随距离误差',r['distance_error_cm'],'cm'),
            ('人体定位误差',r.get('position_cm'),'cm'),('灯头指向误差',r['lamp_deg'],'°')]):
        x=39+165*j
        txt(d,(x,556),label,16,MUTED)
        number=f'{value:.2f} {unit}' if value is not None else '—'
        txt(d,(x,597),number,24,INK,'mono')
        if j<2: d.line((x+147,547,x+147,612),fill=LINE)
    phase='直线行走'
    if r['case']=='turn':
        phase='入弯前直行' if r['time_s']<LEAD_S else ('左转中' if r['time_s']<LEAD_S+ARC_S else '出弯后直行')
    txt(d,(24,656),f"{phase}   ·   目标间距 {r['setpoint_m']:.2f} m",19,INK,'bold')
    txt(d,(974,656),f"SIM +{r['time_s']:05.1f} s",19,TEAL,'mono','rm')
    d.rectangle((24,679,975,683),fill=LINE)
    d.rectangle((24,679,24+round(951*i/max(1,len(rows)-1)),683),fill=TEAL)
    return im


def render(out):
    out=Path(out)
    result=json.loads((out/'result.json').read_text())
    case=result['case']
    if not result['success']: raise ValueError('Requires a completed and verified walking trial')
    rows=[json.loads(line) for line in (out/'frames.jsonl').read_text().splitlines()]
    if len(rows)!=result['frames'] or any(r['case']!=case for r in rows): raise ValueError('Inconsistent recording')
    count=92 if case=='straight' else 112
    selected=sorted(set(np.linspace(0,len(rows)-1,min(count,len(rows)),dtype=int))|
        {j for i in range(1,len(rows)) if rows[i]['valid']!=rows[i-1]['valid'] for j in (i-1,i)})
    streams={v:read_selected(out/(v+'.avi'),{rows[i][v+'_index'] for i in selected}) for v in ('camera','scene')}
    tracks=map_tracks(rows); projection=scene_projection()
    frames=[]; delays=[]
    for j,i in enumerate(selected):
        pics={v:images[rows[i][v+'_index']] for v,images in streams.items()}
        frames.append(frame(rows,i,pics,tracks,projection))
        dt=(rows[selected[j+1]]['stamp_ns']-rows[i]['stamp_ns'])/2e6 if j+1<len(selected) else 950
        delays.append(max(60,round(dt))+(320 if j==0 else 0))
    name='08C_'+case+'_follow.gif'
    tmp=out/(name+'.tmp')
    encode(frames,delays,tmp,reserved_colors=[GREEN,CYAN,PINK,GOLD,HUMAN,TEAL,NAVY,INK,WHITE,PAPER])
    del streams,frames
    duration=0
    with Image.open(tmp) as gif:
        if gif.n_frames!=len(selected) or gif.size!=SIZE or gif.info.get('loop')!=0: raise ValueError('Invalid GIF')
        pixels=[set(),set()]
        for i in range(gif.n_frames):
            gif.seek(i); gif.load(); duration+=gif.info['duration']
            for views,box in zip(pixels,(CAMERA,SCENE)):
                views.add(gif.crop(box).convert('RGB').resize((64,48)).tobytes())
        if min(map(len,pixels))<25: raise ValueError('Frozen camera recording')
    tmp.replace(out/name)
    meta=dict(frames=len(selected),duration_s=duration/1000,name=name,
              sha256=hashlib.sha256((out/name).read_bytes()).hexdigest())
    atomic_json(out/'gif.json',meta)
    dest=STAGE/'output'; dest.mkdir(exist_ok=True)
    for record,output in [(name,name),('frames.csv',case+'_frames.csv')]:
        tmp=dest/(out.parent.name+'-'+output+'.tmp')
        tmp.write_bytes((out/record).read_bytes()); tmp.replace(dest/output)
    atomic_json(dest/(case+'_result.json'),dict(run=out.parent.name,experiment=result,gif=meta))
    print('Verified',dest/name,meta['frames'],'frames',flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('run',type=Path); render(p.parse_args().run)
