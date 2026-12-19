"""A two-chapter GIF from the raw camera video, not detector predictions drawn on a model."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import cv2
import numpy as np
from PIL import Image, ImageDraw
from graphics import INK, MUTED, NAVY, WHITE, PAPER, TEAL, AMBER, RED, LINE, card, fit_picture, panel_label, txt
from lighting_base_camera.render import encode
from lighting_evaluation.processes import atomic_json
from .config import STAGE

SIZE=(1000,680)
TITLE={'person_turn':'车静止 · 人原地转一圈', 'vehicle_orbit':'人静止 · 车绕人一圈'}
VIEW={'front':'正面','side':'侧面','back':'背面','all':'全部'}
GREEN='#0aa478'


def plan_view(d,rows,index,box):
    x0,y0,x1,y1=box
    cx,cy=(x0+x1)/2,(y0+y1)/2
    r=rows[index]
    center=np.array(r['body_xy'])
    scale=min(x1-x0,y1-y0)/5.5
    def p(xy):
        dx,dy=np.asarray(xy)-center
        return cx+scale*dx,cy-scale*dy
    d.rounded_rectangle(box,radius=5,fill='#edf3f0')
    path=[p(v['base_xy']) for v in rows[:index+1]]
    if len(path)>1: d.line(path,fill=TEAL,width=2)
    cx,cy=p(center)
    a=r['body_yaw']
    tip=(cx+18*math.cos(a),cy-18*math.sin(a))
    d.ellipse((cx-4,cy-4,cx+4,cy+4),fill=AMBER)
    d.line([(cx,cy),tip],fill=AMBER,width=3)
    d.polygon([tip,(tip[0]-6*math.cos(a+.5),tip[1]+6*math.sin(a+.5)),
                   (tip[0]-6*math.cos(a-.5),tip[1]+6*math.sin(a-.5))],fill=AMBER)
    bx,by=path[-1]
    d.line([(bx,by),(cx,cy)],fill='#a3bbb3',width=1)
    a=r['base_yaw']
    d.polygon([(bx+n*math.cos(v),by-n*math.sin(v)) for n,v in ((8,a),(6,a+2.5),(6,a-2.5))],fill=TEAL)


def draw(rows,i,images,stat,elapsed_progress):
    row=rows[i]; case=row['case']
    im=Image.new('RGB',SIZE,PAPER)
    d=ImageDraw.Draw(im)
    d.rounded_rectangle((23,15,100,69),radius=8,fill=NAVY)
    txt(d,(62,30),'STAGE',12,'#b8d8ce','mono','mm'); txt(d,(62,52),'08A',26,WHITE,'mono','mm')
    txt(d,(117,29),'MOBILE LIGHTING ROBOT  /  YOLOX-NANO',14,TEAL,'mono')
    txt(d,(116,57),'底盘云台相机 · 单人检测',26,INK,'bold')
    txt(d,(976,48),TITLE[case],20,TEAL,'bold','rm')
    card(d,(23,81,657,596)); panel_label(d,38,105,'底盘相机 RGB 实录')
    ox,oy,s=fit_picture(im,images['camera'],(35,126,645,566))
    if not row['hit']:
        gx,gy,gx1,gy1=row['truth_box']
        d.rectangle((ox+s*gx,oy+s*gy,ox+s*gx1,oy+s*gy1),outline=RED,width=2)
    for candidate in row['candidates']:
        x0,y0,x1,y1=candidate['box']
        color=GREEN if row['hit'] and abs(candidate['score']-row['score'])<1e-7 else AMBER
        coords=(ox+s*x0,oy+s*y0,ox+s*x1,oy+s*y1)
        d.rectangle(coords,outline=color,width=3)
        left,top=coords[0],max(127,coords[1]-23)
        d.rectangle((left,top,left+126,top+21),fill=NAVY)
        txt(d,(left+5,top+10),f"person {candidate['score']:.2f}",15,WHITE,'mono')
    txt(d,(38,579),'匹配到人物' if row['hit'] else '本帧漏检 · 红框为仿真参考',17,TEAL if row['hit'] else RED,'bold')
    txt(d,(639,579),f"视角 {VIEW[row['view']]}   {row['view_deg']:+.1f}°",17,INK,'bold','rm')
    card(d,(668,81,977,350)); panel_label(d,682,105,'Gazebo 场景实录')
    fit_picture(im,images['scene'],(678,125,966,279),PAPER)
    plan_view(d,rows,i,(684,285,837,344))
    txt(d,(842,300),'橙箭头 · 人朝向',13,AMBER)
    txt(d,(842,328),'青线 · 车轨迹',13,TEAL)
    card(d,(668,359,977,596)); panel_label(d,682,384,'本段完整统计')
    txt(d,(685,417),'视角',15,MUTED); txt(d,(859,417),'检出 / 总帧',14,MUTED,'normal','rm')
    txt(d,(960,417),'检出率',14,MUTED,'normal','rm')
    for j,k in enumerate(('front','side','back')):
        m=stat[k]; y=448+34*j
        txt(d,(685,y),VIEW[k],17,INK,'bold')
        txt(d,(860,y),f"{m['hits']} / {m['frames']}",17,INK,'mono','rm')
        txt(d,(960,y),f"{100*m['rate']:.1f}%",17,TEAL,'mono','rm')
    d.line((685,539,961,539),fill=LINE)
    txt(d,(685,565),'最长连续漏检',16,MUTED)
    txt(d,(960,565),f"{stat['all']['longest_miss_s']:.1f} s",21,INK,'mono','rm')
    txt(d,(25,623),f"实测转角  {elapsed_progress[i]:.1f}°",21,INK,'bold')
    txt(d,(975,623),f"SIM +{(row['stamp_ns']-rows[0]['stamp_ns'])/1e9:05.1f} s",18,TEAL,'mono','rm')
    txt(d,(25,652),'单人站位固定 · 检测阈值 0.30 · 与人物投影框 IoU ≥ 0.50 计为检出',15,MUTED)
    d.rectangle((25,672,974,676),fill=LINE)
    d.rectangle((25,672,25+round(949*i/max(1,len(rows)-1)),676),fill=TEAL)
    return im


def selected_indices(rows):
    indices=set(np.linspace(0,len(rows)-1,min(len(rows),78),dtype=int))
    for i in range(1,len(rows)):
        if rows[i]['view']!=rows[i-1]['view'] or rows[i]['hit']!=rows[i-1]['hit']:
            indices.update((i-1,i))
    return sorted(indices)


def read_selected(path,indices):
    cap=cv2.VideoCapture(str(path))
    frames={}
    if not cap.isOpened(): raise ValueError('Unreadable recording '+str(path))
    try:
        for i in range(max(indices)+1):
            if not cap.grab(): raise ValueError('Short recording '+str(path))
            if i in indices:
                ok,bgr=cap.retrieve()
                if not ok: raise ValueError('Unreadable video frame')
                frames[i]=Image.fromarray(cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB))
    finally: cap.release()
    return frames


def render(out):
    out=Path(out)
    result=json.loads((out/'result.json').read_text())
    if not result['success']: raise ValueError('A complete verified run is required')
    all_rows=[json.loads(line) for line in (out/'frames.jsonl').read_text().splitlines()]
    groups={case:[r for r in all_rows if r['case']==case] for case in TITLE}
    choices={case:selected_indices(rows) for case,rows in groups.items()}
    cameras=read_selected(out/'camera.avi',{groups[c][i]['camera_index'] for c in TITLE for i in choices[c]})
    scenes=read_selected(out/'scene.avi',{groups[c][i]['scene_index'] for c in TITLE for i in choices[c]})
    # One palette serves both chapters. Encode at camera speed / 4.5.
    frames,delays,chapters=[],[],{}
    for case,rows in groups.items():
        choice=choices[case]
        angles=[r['body_yaw'] for r in rows] if case=='person_turn' else [
            math.atan2(r['base_xy'][1]-r['body_xy'][1],r['base_xy'][0]-r['body_xy'][0]) for r in rows]
        yaw=np.degrees(np.unwrap(angles)); yaw-=yaw[0]
        chapters[case]={'first_frame':len(frames),'frames':len(choice),'raw_exposures':len(rows)}
        for j,i in enumerate(choice):
            r=rows[i]
            frames.append(draw(rows,i,dict(camera=cameras[r['camera_index']],scene=scenes[r['scene_index']]),
                               result['motions'][case]['detection'],yaw))
            delay=round((rows[choice[j+1]]['stamp_ns']-r['stamp_ns'])/1e6/4.5) if j+1<len(choice) else 1300
            delays.append(max(50,delay)+(400 if j==0 else 0))
    del cameras, scenes
    name='08A_person_detection.gif'
    tmp=out/(name+'.tmp')
    encode(frames,delays,tmp,reserved_colors=[GREEN,TEAL,AMBER,RED,NAVY,INK,WHITE])
    with Image.open(tmp) as movie:
        if movie.n_frames!=len(frames) or movie.size!=SIZE or movie.info.get('loop')!=0:
            raise ValueError('GIF verification failed')
        n=0; views=set()
        for j in range(movie.n_frames):
            movie.seek(j); movie.load(); n+=movie.info['duration']
            views.add(movie.crop((38,126,644,566)).resize((64,48)).convert('RGB').tobytes())
        if len(views)<50: raise ValueError('Camera pixels are frozen')
    tmp.replace(out/name)
    content=(out/name).read_bytes()
    meta=dict(name=name,frames=len(frames),duration_s=n/1000,size=SIZE,chapters=chapters,
              sha256=hashlib.sha256(content).hexdigest())
    atomic_json(out/'gif.json',meta)
    dest=STAGE/'output'; dest.mkdir(exist_ok=True)
    for fn in (name,'detection_rates.csv'):
        temp=dest/(out.name+'-'+fn+'.tmp')
        temp.write_bytes((out/fn).read_bytes()); temp.replace(dest/fn)
    atomic_json(dest/'experiment.json',dict(run=out.name,experiment=result,gif=meta))
    print('Verified GIF',dest/name,meta,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('run',type=Path); render(p.parse_args().run)
