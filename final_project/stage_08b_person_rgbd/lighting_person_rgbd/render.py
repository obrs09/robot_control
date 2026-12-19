"""Render actual synchronized colour, depth and scene recordings from a verified trial."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from graphics import INK, LINE, MUTED, NAVY, PAPER, TEAL, WHITE, card, cross, fit_picture, panel_label, txt
from lighting_base_camera.render import encode
from lighting_dual_gimbal.render import CYAN, GOLD, geometry_overlay
from lighting_evaluation.processes import atomic_json
from lighting_memory_orbit.render import scene_projection
from lighting_person_detection.render import TITLE, VIEW, read_selected, selected_indices
from .config import STAGE

SIZE=(1000,710)
GREEN, PINK='#32d389','#ff83a6'
RGB=(33,122,486,462)
DEPTH=(514,122,967,462)
SCENE=(33,550,337,681)
NAME='08B_person_rgbd.gif'


def sample_marks(draw, row, origin):
    left,top,scale=origin
    for candidate in row['candidates']:
        x,y,r,b=candidate['box']
        draw.rectangle((left+x*scale,top+y*scale,left+r*scale,top+b*scale),outline=GREEN,width=2)
    tx,ty=row['truth_uv']
    cross(draw,(left+scale*tx,top+scale*ty),6,PINK)
    if row['valid']:
        x,y=row['estimated_uv']
        x,y=left+scale*x,top+scale*y
        draw.ellipse((x-7,y-7,x+7,y+7),outline=CYAN,width=2)


def frame(row, pictures, angle, elapsed, projection):
    canvas=Image.new('RGB',SIZE,PAPER)
    d=ImageDraw.Draw(canvas)
    d.rounded_rectangle((23,15,99,69),radius=8,fill=NAVY)
    txt(d,(61,31),'STAGE',12,'#b8d8ce','mono','mm')
    txt(d,(61,53),'08B',26,WHITE,'mono','mm')
    txt(d,(117,29),'MOBILE LIGHTING ROBOT  /  RGB-D',14,TEAL,'mono')
    txt(d,(116,57),'人体三维定位与灯头对准',26,INK,'bold')
    txt(d,(976,48),TITLE[row['case']],21,TEAL,'bold','rm')
    for box,x,label in [((23,83,497,506),34,'底盘云台相机 · 彩色图'),((504,83,977,506),515,'同次曝光 · 模拟深度图')]:
        card(d,box)
        panel_label(d,x,104,label)
    pos=fit_picture(canvas,pictures['camera'],RGB)
    sample_marks(d,row,pos)
    left,top,scale=fit_picture(canvas,pictures['depth'],DEPTH)
    if row['valid']:
        x,y=row['pixel']
        cross(d,(left+scale*x/2,top+scale*y/2),6,WHITE)
    for x,color,label in [(36,GREEN,'人体框'),(157,CYAN,'实测位置'),(302,PINK,'仿真真值')]:
        d.rounded_rectangle((x,477,x+15,492),radius=3,fill=NAVY)
        if color==CYAN:
            d.ellipse((x+3,480,x+12,489),outline=color,width=2)
        elif color==PINK:
            cross(d,(x+7,485),4,color)
        else:
            d.rectangle((x+3,480,x+12,489),outline=color,width=2)
        txt(d,(x+20,485),label,15,MUTED)
    txt(d,(517,485),'暖色较近 · 冷色较远',15,MUTED)
    depth_label=f"躯干表面 {row['depth_m']:.2f} m" if row['valid'] else '本帧无有效深度定位'
    txt(d,(964,485),depth_label,16,TEAL,'bold','rm')
    card(d,(23,516,497,696))
    panel_label(d,34,535,'场景相机实录与两条实测轴线')
    pos=fit_picture(canvas,pictures['scene'],SCENE,PAPER)
    axes={'camera_origin_world':row['camera_origin'],'camera_axis_world':row['camera_axis'],
          'light_origin_world':row['lamp_origin'],'light_axis_world':row['lamp_axis']}
    geometry_overlay(d,projection,pos,axes,np.array(row['truth_xyz']))
    for y,color,label in [(568,CYAN,'相机光轴'),(595,GOLD,'灯头光轴')]:
        d.line((347,y,365,y),fill=NAVY,width=5)
        d.line((347,y,365,y),fill=color,width=3)
        txt(d,(373,y),label,15,MUTED)
    txt(d,(347,630),f"转角 {angle:.1f}°",17,INK,'bold')
    txt(d,(347,662),VIEW[row['view']],16,TEAL,'bold')
    card(d,(504,516,977,696))
    panel_label(d,515,535,'相对于真实人体躯干的误差')
    txt(d,(964,535),f'SIM +{elapsed:.1f} s',15,MUTED,'mono','rm')
    for j,(label,key,unit) in enumerate([('三维定位','position_cm',' cm'),('灯头指向','lamp_deg','°'),('相机指向','camera_deg','°')]):
        y=574+j*41
        txt(d,(522,y),label,18,INK)
        value=f"{row[key]:.2f}{unit}" if key in row else '—'
        txt(d,(957,y),value,23,TEAL if j==0 else INK,'mono','rm')
        if j<2: d.line((522,y+19,958,y+19),fill=LINE)
    return canvas


def render(out):
    out=Path(out)
    result=json.loads((out/'result.json').read_text())
    if not result['success']: raise ValueError('A completed, verified RGB-D trial is required')
    data=[json.loads(line) for line in (out/'frames.jsonl').read_text().splitlines()]
    stages={name:[r for r in data if r['case']==name] for name in TITLE}
    all_frames,delays,chapters=[],[],{}
    projection=scene_projection()
    for name,rows in stages.items():
        choice=sorted(set(selected_indices(rows))|{
            j for i in range(1,len(rows)) if rows[i]['valid']!=rows[i-1]['valid'] for j in (i-1,i)})
        recordings={v:read_selected(out/(v+'.avi'),{rows[i][v+'_index'] for i in choice})
                    for v in ('camera','depth','scene')}
        headings=[r['body_yaw'] for r in rows] if name=='person_turn' else [
            math.atan2(r['base_xy'][1]-r['body_xy'][1],r['base_xy'][0]-r['body_xy'][0]) for r in rows]
        angles=np.degrees(np.unwrap(headings)); angles-=angles[0]
        chapters[name]=dict(first_frame=len(all_frames),frames=len(choice),raw_exposures=len(rows))
        for j,i in enumerate(choice):
            r=rows[i]
            pictures={v:images[r[v+'_index']] for v,images in recordings.items()}
            all_frames.append(frame(r,pictures,angles[i],(r['stamp_ns']-rows[0]['stamp_ns'])/1e9,projection))
            delay=(rows[choice[j+1]]['stamp_ns']-r['stamp_ns'])/4.5e6 if j+1<len(choice) else 1300
            delays.append(max(50,round(delay))+(400 if j==0 else 0))
        del recordings
    tmp=out/(NAME+'.tmp')
    encode(all_frames,delays,tmp,reserved_colors=[GREEN,PINK,CYAN,GOLD,TEAL,NAVY,WHITE,INK,PAPER])
    expected=len(all_frames)
    del all_frames
    with Image.open(tmp) as gif:
        if gif.n_frames!=expected or gif.size!=SIZE or gif.info.get('loop')!=0:
            raise ValueError('Invalid GIF header')
        duration=0
        for chapter in chapters.values():
            seen=[set(),set()]
            for i in range(chapter['first_frame'],chapter['first_frame']+chapter['frames']):
                gif.seek(i); gif.load()
                duration+=gif.info['duration']
                for samples,box in zip(seen,(RGB,DEPTH)):
                    samples.add(gif.crop(box).convert('RGB').resize((64,48)).tobytes())
            if min(map(len,seen))<20: raise ValueError('Frozen RGB or depth recording')
    tmp.replace(out/NAME)
    meta=dict(name=NAME,frames=expected,duration_s=duration/1000,size=SIZE,chapters=chapters,
              sha256=hashlib.sha256((out/NAME).read_bytes()).hexdigest())
    atomic_json(out/'gif.json',meta)
    dest=STAGE/'output'; dest.mkdir(exist_ok=True)
    for filename in (NAME,'tracking_errors.csv'):
        temp=dest/(out.name+'-'+filename+'.tmp')
        temp.write_bytes((out/filename).read_bytes())
        temp.replace(dest/filename)
    atomic_json(dest/'experiment.json',dict(run=out.name,experiment=result,gif=meta))
    print('Verified GIF',dest/NAME,expected,'frames',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('run',type=Path)
    render(parser.parse_args().run)
