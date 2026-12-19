"""Export a synchronized, two-camera GIF from one completed headless trial."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageColor, ImageDraw
from graphics import (INK,MUTED,NAVY,PAPER,TEAL,WHITE,AMBER,card,cross,
                      fit_picture,numeric,panel_label,txt)
from lighting_evaluation.processes import atomic_json

PHASES={'acquire':'原地启用自动对准','stationary':'原地稳定跟踪','lift_up':'灯杆升高','lift_down':'灯杆降低',
        'key_w':'W · 底盘前进','key_a':'A · 底盘左转','key_d':'D · 底盘右转','key_s':'S · 底盘后退',
        'stop':'松开按键，底盘停车'}
W,H=1000,612
STAGE=Path(__file__).resolve().parents[1]


def draw_view(canvas,name,picture,row,x):
    d=ImageDraw.Draw(canvas)
    card(d,(x,95,x+465,446))
    panel_label(d,x+16,118,'底盘固定相机  ·  提供目标位置' if name=='base' else '灯头相机  ·  独立验证')
    ox,oy,sc=fit_picture(canvas,picture,(x+13,140,x+452,413),'#e2e8e5')
    center=row.get(name+'_center_px')
    if center and name=='head':
        target=(ox+sc*center[0],oy+sc*center[1])
        d.ellipse((target[0]-5,target[1]-5,target[0]+5,target[1]+5),outline='#128151',width=2)
    if name=='head' and 'head_axis_px' in row:
        u,v=row['head_axis_px']; cross(d,(ox+sc*u,oy+sc*v),8,'#b25406')
    if name=='base':
        txt(d,(x+16,428),'绿色框  ·  AprilTag 0',15,TEAL)
        if 'target_range_m' in row: txt(d,(x+447,428),f"{row['target_range_m']:.2f} m",17,INK,'mono','rm')
    else:
        txt(d,(x+16,428),'绿圈  标签中心',15,TEAL)
        txt(d,(x+180,428),'橙色十字  灯轴投影',15,AMBER)
        if 'head_error_px' in row:
            txt(d,(x+447,428),f"{row['head_error_px']:.1f} px",17,INK,'mono','rm')


def draw_row(row,images,first,last):
    im=Image.new('RGB',(W,H),PAPER); d=ImageDraw.Draw(im)
    d.rounded_rectangle((24,17,104,78),radius=10,fill=NAVY)
    txt(d,(64,34),'STAGE',13,'#b7cfce','mono','mm'); txt(d,(64,59),'07A',27,WHITE,'mono','mm')
    txt(d,(120,33),'MOBILE LIGHTING ROBOT   /   DUAL CAMERA',14,TEAL,'mono')
    txt(d,(118,64),'底盘相机定位，云台照向 AprilTag',29,INK,'bold')
    txt(d,(974,52),'Gazebo 双相机同步实录',17,MUTED,'normal','rm')
    draw_view(im,'base',images['base'],row,24); draw_view(im,'head',images['head'],row,511)
    fields=[('灯杆伸长',row.get('lift_joint'),100,'cm'),('云台水平角',row.get('pan_joint'),180/math.pi,'deg'),
            ('云台俯仰角',row.get('tilt_joint'),180/math.pi,'deg'),('灯轴落点误差',row.get('spot_error_m'),100,'cm')]
    for i,(label,value,scale,unit) in enumerate(fields):
        x=26+240*i
        txt(d,(x,472),label,16,MUTED)
        txt(d,(x,507),numeric(None if value is None else value*scale,'.2f')+' '+unit,26,TEAL if i==3 else INK,'mono')
    d.line((25,529,975,529),fill='#c4d1ce')
    txt(d,(25,553),PHASES[row['phase']],22,INK,'bold')
    txt(d,(973,553),f"SIM +{row['sim_s']-first:04.1f} s",18,TEAL,'mono','rm')
    txt(d,(25,582),'灯轴落点误差由仿真真值独立测量。两幅图像的时间戳相同。',15,MUTED)
    extent=round(949*(row['sim_s']-first)/(last-first))
    d.rectangle((25,602,974,606),fill='#c4d1ce'); d.rectangle((25,602,25+extent,606),fill=TEAL)
    return im


def encode(frames,delays,path,reserved_colors=()):
    # A shared palette prevents stationary backgrounds from changing between frames.
    mosaic=Image.new('RGB',(250*5,153*4),PAPER)
    for j,idx in enumerate(np.linspace(0,len(frames)-1,20,dtype=int)):
        mosaic.paste(frames[idx].resize((250,153),Image.BILINEAR),(j%5*250,j//5*153))
    count=256-len(reserved_colors)
    pal=mosaic.quantize(colors=count,method=Image.MEDIANCUT,dither=Image.NONE)
    if reserved_colors:
        # Thin ray overlays can be absent from a palette learned from the scene.
        pal.putpalette(pal.getpalette()[:3*count]+[v for c in reserved_colors for v in ImageColor.getrgb(c)])
    indexed=[frame.quantize(palette=pal,dither=Image.NONE) for frame in frames]
    indexed[0].save(path,format='GIF',save_all=True,append_images=indexed[1:],duration=delays,
                    loop=0,optimize=False,disposal=1)


def verify(path,expected,row_count):
    with Image.open(path) as movie:
        if movie.size!=(W,H) or movie.info.get('loop')!=0 or movie.n_frames!=expected:
            raise ValueError('Wrong GIF frame count, size or loop setting')
        views={name:set() for name in ('base','head')}; duration=0
        for i in range(movie.n_frames):
            movie.seek(i); movie.load(); duration+=movie.info['duration']
            for name,x in [('base',24),('head',511)]:
                pixels=movie.convert('RGB').crop((x+13,140,x+452,413)).resize((96,60),Image.BOX)
                views[name].add(hashlib.sha256(pixels.tobytes()).digest())
        if min(map(len,views.values()))<10: raise ValueError('A camera view is frozen')
        return dict(file=path.name,frames=expected,source_pairs=row_count,seconds=duration/1000,
                    resolution=[W,H],sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def render(out):
    out=Path(out)
    if not json.loads((out/'result.json').read_text())['success']: raise ValueError('Trial did not pass')
    rows=[json.loads(line) for line in (out/'samples.jsonl').read_text().splitlines()]
    ts=np.array([r['sim_s'] for r in rows])
    if len(ts)<2 or not np.all(np.diff(ts)>0): raise ValueError('Camera stamps are not strictly increasing')
    idx=set(np.searchsorted(ts,np.linspace(ts[0],ts[-1],min(116,len(ts)))).tolist())
    idx.update(i for i in range(1,len(rows)) if rows[i]['phase']!=rows[i-1]['phase'])
    idx=sorted(idx)
    caps={n:cv2.VideoCapture(str(out/(n+'.avi'))) for n in ('base','head')}
    frames=[]
    try:
        if any(int(c.get(cv2.CAP_PROP_FRAME_COUNT))!=len(rows) for c in caps.values()):
            raise ValueError('Source video/measurement length differs')
        used=set(idx)
        for i,row in enumerate(rows):
            images={}
            for name,cap in caps.items():
                if not cap.grab(): raise ValueError('Missing source frame')
                if i in used:
                    ok,pixels=cap.retrieve()
                    if not ok: raise ValueError('Cannot decode source frame')
                    images[name]=Image.fromarray(cv2.cvtColor(pixels,cv2.COLOR_BGR2RGB))
            if i in used: frames.append(draw_row(row,images,ts[0],ts[-1]))
    finally:
        for cap in caps.values(): cap.release()
    delays=[max(40,round(100*(ts[b]-ts[a])/1.5)*10) for a,b in zip(idx,idx[1:])]
    delays[0]+=350; delays.append(1250)
    name='07A_base_camera_tracking.gif'
    path=out/name
    tmp=out/(name+'.tmp')
    encode(frames,delays,tmp)
    meta=verify(tmp,len(frames),len(rows)); meta['file']=name
    tmp.replace(path)
    # Keep each historical run reproducible, and publish an atomically replaced user copy.
    result_dir=STAGE/'output'; result_dir.mkdir(exist_ok=True)
    published=result_dir/name
    staging=result_dir/(out.name+'.gif.tmp')
    staging.write_bytes(path.read_bytes()); staging.replace(published)
    atomic_json(out/'gif.json',meta)
    return meta


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('run',type=Path)
    print(render(parser.parse_args().run))
