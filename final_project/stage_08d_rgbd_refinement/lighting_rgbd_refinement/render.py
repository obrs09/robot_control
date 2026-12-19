"""Render paired, time-matched recorded views for one complete route."""
from bisect import bisect_left
import hashlib
import json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from graphics import INK,LINE,MUTED,NAVY,PAPER,TEAL,WHITE,card,fit_picture,panel_label,txt
from lighting_base_camera.render import encode
from lighting_dual_gimbal.render import CYAN,GOLD,geometry_overlay
from lighting_memory_orbit.render import scene_projection
from lighting_person_detection.render import read_selected
from lighting_person_rgbd.render import PINK,GREEN,sample_marks
from lighting_person_follow.walk import LEAD_S,ARC_S

SIZE=(1040,724)
MODES=('baseline','optimized')
TITLES={'straight':'直线跟随','turn':'90° 转弯跟随'}
OLD='#94602f'
RGB_REGIONS=((33,119,499,414),(542,119,1008,414))
SCENE_REGIONS=((34,473,243,610),(543,473,752,610))


def pair_rows(rows):
    times=[[r['time_s'] for r in group] for group in rows]
    count=100 if rows[0][0]['case']=='straight' else 122
    choice=np.linspace(0,len(rows[0])-1,count,dtype=int)
    pairs=[]
    for i in choice:
        t=times[0][i]
        j=bisect_left(times[1],t)
        j=min(range(max(0,j-1),min(len(times[1]),j+1)),key=lambda k:abs(times[1][k]-t))
        if abs(times[1][j]-t)>.105: raise ValueError('Unmatched route-relative timestamps')
        pairs.append((i,j))
    return pairs


def panel(im,d,index,r,images,projection):
    x=23+509*index
    color=(OLD,TEAL)[index]
    card(d,(x,76,x+488,623))
    panel_label(d,x+12,98,('8C  原定位','8D  深度轮廓校正')[index])
    txt(d,(x+472,98),f"{r['time_s']:.2f} s",15,MUTED,'mono','rm')
    pos=fit_picture(im,images['camera'],RGB_REGIONS[index],PAPER)
    sample_marks(d,r,pos)
    txt(d,(x+15,433),'绿框  人体     青圈  估计点     粉十字  真值',15,MUTED)
    d.line((x+13,453,x+474,453),fill=LINE)
    pos=fit_picture(im,images['scene'],SCENE_REGIONS[index],PAPER)
    axes={'camera_origin_world':r['camera_origin'],'camera_axis_world':r['camera_axis'],
          'light_origin_world':r['lamp_origin'],'light_axis_world':r['lamp_axis']}
    geometry_overlay(d,projection,pos,axes,np.array(r['truth_xyz']))
    left=x+235; right=x+471
    for j,(label,key,unit) in enumerate([('实际间距','distance_m','m'),('间距偏差','signed_distance_error_cm','cm'),
            ('三维定位误差','position_cm','cm'),('灯轴误差','lamp_deg','°')]):
        y=476+j*37
        txt(d,(left,y),label,15,MUTED)
        val=r[key]
        number=f'{val:+.1f}' if key=='signed_distance_error_cm' else f'{val:.2f}'
        txt(d,(right,y),number+' '+unit,19,color,'mono','rm')


def draw(case,pair,images,projection,span):
    im=Image.new('RGB',SIZE,PAPER); d=ImageDraw.Draw(im)
    d.rounded_rectangle((23,13,99,64),radius=7,fill=NAVY)
    txt(d,(61,28),'STAGE',12,'#b8d8ce','mono','mm')
    txt(d,(61,49),'08D',24,WHITE,'mono','mm')
    txt(d,(115,26),'MOBILE LIGHTING ROBOT   /   RGB-D',14,TEAL,'mono')
    txt(d,(114,51),TITLES[case]+' · 人体定位前后对照',25,INK,'bold')
    txt(d,(1014,43),f"目标间距  {pair[0]['setpoint_m']:.2f} m",21,TEAL,'bold','rm')
    for i,r in enumerate(pair): panel(im,d,i,r,images[i],projection)
    t=pair[0]['time_s']
    phase='直线行走' if case=='straight' else ('入弯前直行' if t<LEAD_S else ('左转中' if t<LEAD_S+ARC_S else '出弯后直行'))
    txt(d,(26,653),phase,21,INK,'bold')
    txt(d,(1014,653),'间距偏差为负值时，车比设定距离更靠近人',16,MUTED,'normal','rm')
    txt(d,(26,688),'两次独立仿真按人物起步时间对齐 · 外景青线为相机轴，金线为灯轴',15,MUTED)
    d.rectangle((25,712,1014,716),fill=LINE)
    d.rectangle((25,712,25+round(989*np.clip(t/span,0.,1.)),716),fill=TEAL)
    return im


def render(root,case):
    root=Path(root)
    dirs=[root/mode/case for mode in MODES]
    results=[json.loads((d/'result.json').read_text()) for d in dirs]
    if not all(r['success'] and r['case']==case and r['estimator']==m for r,m in zip(results,MODES)):
        raise ValueError('Cannot render unverified or unpaired results')
    rows=[[json.loads(l) for l in (d/'frames.jsonl').read_text().splitlines()] for d in dirs]
    pairs=pair_rows(rows)
    recordings=[]
    for j,d in enumerate(dirs):
        recordings.append({v:read_selected(d/(v+'.avi'),{rows[j][pair[j]][v+'_index'] for pair in pairs})
                           for v in ('camera','scene')})
    frames=[]; delays=[]; projection=scene_projection()
    for i,pair in enumerate(pairs):
        measured=[rows[j][k] for j,k in enumerate(pair)]
        pics=[{v:stored[r[v+'_index']] for v,stored in streams.items()} for r,streams in zip(measured,recordings)]
        frames.append(draw(case,measured,pics,projection,results[0]['duration_s']))
        dt=(rows[0][pairs[i+1][0]]['time_s']-measured[0]['time_s'])*500 if i+1<len(pairs) else 1050
        delays.append(max(50,round(dt))+(320 if i==0 else 0))
    name='08D_'+case+'_comparison.gif'; tmp=root/(name+'.tmp')
    encode(frames,delays,tmp,reserved_colors=[PINK,CYAN,GREEN,GOLD,NAVY,TEAL,OLD,WHITE,INK,PAPER])
    del frames,recordings
    with Image.open(tmp) as gif:
        if gif.size!=SIZE or gif.n_frames!=len(pairs) or gif.info.get('loop')!=0: raise ValueError('Invalid GIF')
        samples=[set() for _ in range(4)]; duration=0
        for i in range(gif.n_frames):
            gif.seek(i); gif.load(); duration+=gif.info['duration']
            for seen,box in zip(samples,(*RGB_REGIONS,*SCENE_REGIONS)):
                seen.add(gif.crop(box).convert('RGB').resize((64,42)).tobytes())
        if min(map(len,samples))<23: raise ValueError('A recorded camera view froze')
    tmp.replace(root/name)
    return dict(name=name,frames=len(pairs),duration_s=duration/1000,
                max_pair_offset_ms=1000*max(abs(rows[0][i]['time_s']-rows[1][j]['time_s']) for i,j in pairs),
                sha256=hashlib.sha256((root/name).read_bytes()).hexdigest())
