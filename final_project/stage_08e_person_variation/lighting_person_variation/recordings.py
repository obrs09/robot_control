"""Encode time-aligned real Gazebo recordings, by subject and by route."""
from bisect import bisect_left
import math
import numpy as np
from PIL import Image, ImageDraw
from graphics import INK, LINE, MUTED, NAVY, PAPER, TEAL, WHITE, card, fit_picture, txt
from lighting_base_camera.render import encode
from lighting_dual_gimbal.render import CYAN, GOLD, geometry_overlay
from lighting_memory_orbit.render import scene_projection
from lighting_person_detection.render import read_selected
from lighting_person_rgbd.render import GREEN, PINK, sample_marks
from .people import PEOPLE
from .scoring import sha

TITLES = {'straight':'直线跟随', 'turn':'90° 左转跟随'}
COLORS = dict(reference='#596b74', compact='#117b69', broad='#ad512c', tall='#456da2')


def layout(count):
    cols = 1 if count==1 else 2
    size = (766, 496) if count==1 else (1118, 94 + 334*math.ceil(count/cols))
    width = (size[0]-22)//cols
    height = 398 if count==1 else 326
    boxes = []
    for index in range(count):
        x, y = 12+(index%cols)*width, 64+(index//cols)*(height+8)
        camera_width = 424 if count==1 else 310
        boxes.append(((x,y,x+width-8,y+height),
                      (x+12,y+43,x+camera_width,y+height-47),
                      (x+camera_width+12,y+53,x+width-21,y+height//2)))
    return size, boxes


def frame(case, group, boxes, size, duration, projection):
    im = Image.new('RGB',size,PAPER)
    d = ImageDraw.Draw(im)
    txt(d,(18,32),'8E',26,TEAL,'mono')
    txt(d,(74,32),TITLES[case]+' · 跨人物跟随',25,INK,'bold')
    txt(d,(size[0]-19,32),'8D 原标定    /    设定 2.35 m',18,MUTED,'normal','rm')
    for (person,r,camera,scene,model_height),(card_box,camera_box,scene_box) in zip(group,boxes):
        x,y,right,bottom = card_box
        color = COLORS[person]
        card(d,card_box)
        d.rounded_rectangle((x+12,y+11,x+17,y+32),radius=2,fill=color)
        description=PEOPLE[person]['label']+'   '+PEOPLE[person]['garment']
        txt(d,(x+25,y+22),description,17,INK,'bold')
        txt(d,(right-12,y+22),f'{model_height:.2f} m',16,color,'mono','rm')
        pos = fit_picture(im,camera,camera_box,PAPER)
        sample_marks(d,r,pos)
        pos = fit_picture(im,scene,scene_box,PAPER)
        axes = dict(camera_origin_world=r['camera_origin'],camera_axis_world=r['camera_axis'],
                    light_origin_world=r['lamp_origin'],light_axis_world=r['lamp_axis'])
        geometry_overlay(d,projection,pos,axes,np.asarray(r['truth_xyz']))
        sx = scene_box[0]
        by = scene_box[3]+14
        values = [('实际间距',f"{r['distance_m']:.3f} m"),
                  ('间距偏差',f"{r['signed_distance_error_cm']:+.1f} cm"),
                  ('三维定位',f"{r['position_cm']:.1f} cm" if r['valid'] else '无估计'),
                  ('灯轴误差',f"{r['lamp_deg']:.2f}°")]
        for j,(label,value) in enumerate(values):
            yy=by+25*j
            txt(d,(sx,yy),label,14,MUTED)
            txt(d,(right-13,yy),value,16,color,'mono' if value!='无估计' else 'normal','rm')
        txt(d,(x+14,bottom-22),'底盘相机    绿框 人体  /  青圈 估计  /  粉十字 真值',14,MUTED)
        txt(d,(right-13,bottom-22),'外景金线  实际灯轴',14,MUTED,'normal','rm')
    t=group[0][1]['time_s']
    txt(d,(17,size[1]-16),f'SIM  {t:05.2f} s',15,TEAL,'mono')
    d.rectangle((169,size[1]-18,size[0]-18,size[1]-14),fill=LINE)
    d.rectangle((169,size[1]-18,169+int((size[0]-187)*min(1,t/duration)),size[1]-14),fill=TEAL)
    return im


def render(root, case, entries, output, stem):
    people=list(entries)
    first=entries[people[0]]['rows']
    count=80 if case=='straight' else 96
    elapsed=[first[i]['time_s'] for i in np.linspace(0,len(first)-1,count,dtype=int)]
    recordings={}
    offsets=[]
    for person,e in entries.items():
        times=[r['time_s'] for r in e['rows']]
        rows=[]
        for t in elapsed:
            i=bisect_left(times,t)
            j=min(range(max(0,i-1),min(len(times),i+1)),key=lambda k:abs(times[k]-t))
            offsets.append(abs(times[j]-t))
            rows.append(e['rows'][j])
        out=root/person/case
        videos={k:read_selected(out/(k+'.avi'),{r[k+'_index'] for r in rows}) for k in ('camera','scene')}
        recordings[person]=(rows,videos)
    if max(offsets)>.105:
        raise ValueError('Video exposures do not align to the same walk time')
    size,boxes=layout(len(people))
    projection=scene_projection()
    frames=[]; delays=[]
    for i,t in enumerate(elapsed):
        group=[]
        for person,(rows,vid) in recordings.items():
            r=rows[i]
            group.append((person,r,vid['camera'][r['camera_index']],vid['scene'][r['scene_index']],
                          entries[person]['result']['standing_extents_m']['height']))
        frames.append(frame(case,group,boxes,size,entries[people[0]]['result']['duration_s'],projection))
        delays.append(round(500*(elapsed[i+1]-t)) if i+1<count else 900)
    delays[0]+=250
    # Encoding and reopening happen off screen. Publish only after checking both
    # native views for motion and validating the full frame count and loop.
    tmp=output/('.'+stem+'.encoding')
    encode(frames,delays,tmp,reserved_colors=[PINK,GREEN,GOLD,CYAN,TEAL,NAVY,WHITE,INK,PAPER,*COLORS.values()])
    del frames,recordings
    with Image.open(tmp) as gif:
        if gif.n_frames!=count or gif.size!=size or gif.info.get('loop')!=0:
            raise ValueError('Invalid encoded recording')
        signatures=[set() for _ in range(2*len(people))]
        seconds=0
        for i in range(gif.n_frames):
            gif.seek(i); gif.load()
            seconds+=gif.info['duration']/1000
            for (_,rgb,scene),camera_views,scene_views in zip(boxes,signatures[::2],signatures[1::2]):
                for region,seen in ((rgb,camera_views),(scene,scene_views)):
                    seen.add(gif.crop(region).convert('RGB').resize((48,32)).tobytes())
        if min(map(len,signatures))<20:
            raise ValueError('Recorded camera or scene is static')
    path=output/(stem+'.gif')
    tmp.replace(path)
    return dict(name=path.name,frames=count,size=size,duration_s=round(seconds,3),sha256=sha(path),
                max_alignment_ms=round(1000*max(offsets),3))
