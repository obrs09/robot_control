"""Make stage GIFs from captured Gazebo pixels and contemporaneous ROS messages."""
import bisect
import json
import math
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw

from graphics import (HERE,INK,MUTED,WHITE,TEAL,AMBER,RED,LINE,PALE,NAVY,MINT,GOLD,
                      card,cross,dot,encode,fit_picture,footer,numeric,panel_label,
                      plan,row,sheet,txt)

EVENTS={
    '01':{'ready':'接收物理仿真画面','drop':'蓝色方块自由下落','received':'接收落地画面和 ROS 消息'},
    '02':{'forward':'按 W 前进并停车','turn':'按 A 左转并停车','joints':'升高灯杆，转动水平与俯仰关节','home':'三个关节返回零位'},
    '03':{'acquire':'识别正前方的 AprilTag','offset':'移动标签，更新距离与方位角','lost':'标签移出相机视野','recover':'标签返回并重新定位'},
    '04A':{'track':'底盘静止时对准标签','lift':'升高灯杆，灯头自动调整','drive':'底盘边走边转，灯头保持跟踪','lower':'降低灯杆，灯头继续对准'},
    '06B':{'center':'请求照明点对准标签中心','right_up':'请求照明点移向右上方','left_down':'请求照明点移向左下方','restore':'请求照明点回到右上方','lift':'升高灯杆，光束持续指向指定点'},
}
STATES={'idle':'等待启动','approaching':'驶向设定的绕行半径','aligning':'底盘转向圆弧切线','orbiting':'沿标签正面的圆弧行进',
        'completed':'到达有限弧段终点并停车','stopped':'检测到障碍，保持停车','planning':'规划正面绕行路径',
        'navigating':'沿规划路径绕行','following':'沿规划路径绕行','waiting':'等待规划','tracking':'跟随绕行路径'}
NOTES={
    '01':'画面来自测试相机。右侧轨迹取自蓝色方块在每帧图像中的实际位置。',
    '02':'底盘由键盘控制节点驱动，右侧为里程计和三个关节的位置反馈。',
    '03':'相机为 640 × 480，仿真内参 fx = fy = 552.47 px。右侧距离和方位角以底盘为参考。',
    '04A':'左侧观察整机，右侧显示灯头相机画面和同步的指向误差。',
    '04B':'实线为底盘里程计轨迹，黑短线为标签位置。向单面标签正面请求 20° 弧段。',
    '05A':'右侧显示雷达保护状态和输出速度。障碍进入停车距离后，底盘保持停车。',
    '05B':'实线为底盘里程计轨迹，棕色方块为障碍。绕障时灯头持续跟踪正面的标签。',
    '06B':'金色线圈为几何光束的截面，十字为指定点，圆点为灯轴与标签平面的交点。',
}


def images(path, indexes):
    cap=cv2.VideoCapture(str(path))
    if not cap.isOpened(): raise ValueError('Cannot decode '+str(path))
    selected=set(indexes); result={}
    try:
        for i in range(max(indexes)+1):
            if not cap.grab(): raise ValueError(f'Short camera recording {path}, frame {i}')
            if i in selected:
                ok,frame=cap.retrieve()
                if not ok: raise ValueError(f'Bad camera frame {i}')
                result[i]=Image.fromarray(cv2.cvtColor(frame,cv2.COLOR_BGR2RGB))
    finally:
        cap.release()
    return result


def live_tag(im,d,frame,debug):
    if frame['debug_ok']:
        fit_picture(im,debug,(615,150,917,302),'#e2e6e3')
    else:
        d.rectangle((615,150,917,302),fill='#e6eceb')
        txt(d,(766,227),'等待同一时刻的相机帧',15,MUTED,'normal','mm')


def cube_centers(video):
    centers={}
    for k,image in video.items():
        rgb=np.asarray(image,dtype=int)
        r,g,b=rgb[:,:,0],rgb[:,:,1],rgb[:,:,2]
        ys=np.where((b>50)&(b>1.35*r)&(b>1.15*g))[0]
        if len(ys): centers[k]=float(np.mean(ys))
    return centers


def simulator_panel(d,frame,idx,centers):
    panel_label(d,613,120,'方块在相机中的垂直位置')
    x0,y0,x1,y1=627,165,905,261
    d.rounded_rectangle((615,148,916,277),radius=6,fill='#edf4f2')
    ys=list(centers.values()); lo,hi=min(ys),max(ys)
    keys=sorted(centers)
    xy=[(x0+(x1-x0)*(k-keys[0])/max(1,keys[-1]-keys[0]),y0+(y1-y0)*(centers[k]-lo)/max(1,hi-lo))
        for k in keys if k<=idx]
    if len(xy)>1: d.line(xy,fill=TEAL,width=3)
    if xy: dot(d,xy[-1],4,TEAL)
    row(d,310,'仿真时钟',numeric(frame['clock'])+' s')
    row(d,348,'已接收时钟消息',frame['clock_count'])
    d.line((615,373,916,373),fill=LINE)
    txt(d,(617,403),'ROS 示例节点消息',16,MUTED)
    txt(d,(617,443),frame['chatter'],24,TEAL,'mono')


def motor_panel(d,frame):
    panel_label(d,613,120,'底盘反馈')
    od=frame['odom']; js=frame['joints']
    row(d,161,'线速度',numeric(od['v'])+' m/s')
    row(d,201,'转向速度',numeric(math.degrees(od['w']),'.1f')+' deg/s')
    d.line((615,233,916,233),fill=LINE)
    panel_label(d,613,266,'三个关节的位置反馈')
    for y,label,name,factor,unit in [(309,'灯杆升降','lift_joint',100,' cm'),(365,'水平转动','pan_joint',180/math.pi,' deg'),
                                    (421,'俯仰转动','tilt_joint',180/math.pi,' deg')]:
        value=js[name]*factor
        if abs(value)<.05: value=0.
        row(d,y,label,numeric(value,'.1f')+unit,TEAL)


def vision_panel(im,d,r,picture):
    panel_label(d,613,120,'标签局部放大')
    detection=r['detections'] or {}
    tag=r['target'] or {}
    box=(615,150,917,306)
    d.rounded_rectangle(box,radius=6,fill='#e5ebe8')
    if tag.get('valid') and detection.get('corners'):
        # Use the image's own green outline, avoiding stale coordinates at target jumps.
        rgb=np.asarray(picture,dtype=int)
        red,green,blue=rgb[:,:,0],rgb[:,:,1],rgb[:,:,2]
        yy,xx=np.where((green>100)&(green>red*1.8)&(green>blue*1.8))
        if len(xx):
            x,y=(xx.min()+xx.max())/2,(yy.min()+yy.max())/2
            side=max(82,max(xx.max()-xx.min(),yy.max()-yy.min())*1.34)
            x=max(side/2,min(picture.width-side/2,x)); y=max(side/2,min(picture.height-side/2,y))
            crop=picture.crop(tuple(int(q) for q in (x-side/2,y-side/2,x+side/2,y+side/2)))
            fit_picture(im,crop,box,'#e5ebe8')
        else: txt(d,(766,228),'当前画面未检测到标签',16,MUTED,'normal','mm')
    else: txt(d,(766,228),'当前无有效定位',18,MUTED,'normal','mm')
    valid=tag.get('valid',False)
    row(d,344,'识别结果',f"ID {tag['tag_id']}" if valid else 'LOST',TEAL if valid else RED)
    row(d,393,'相对距离',numeric(tag['range_m'])+' m' if valid else '—')
    row(d,442,'方位角',numeric(math.degrees(tag['bearing_rad']),'.1f')+' deg' if valid else '—')


def project_beam(im,beam,cam,viewport):
    if not beam: return
    # odom's z origin is the base link; the surveyed tag position registers the views.
    translation=np.array([3.,-1.4,1.25])-np.asarray(beam['plane_center'])
    yaw,p=cam['yaw'],cam['pitch']
    forward=np.array([math.cos(yaw)*math.cos(p),math.sin(yaw)*math.cos(p),-math.sin(p)])
    left=np.array([-math.sin(yaw),math.cos(yaw),0.])
    up=np.cross(forward,left)
    focal=cam['width']/(2*math.tan(cam['hfov']/2))
    vx,vy,sc=viewport
    def pix(point):
        delta=np.asarray(point)+translation-cam['eye']; z=delta@forward
        if z<=.04: return None
        return (vx+sc*(cam['width']/2-focal*(delta@left)/z),
                vy+sc*(cam['height']/2-focal*(delta@up)/z))
    origin,hit,goal=[pix(beam[k]) for k in ('origin','hit','desired_point')]
    ring=[pix(p) for p in beam['footprint_ring'] if p is not None]
    if origin is None or hit is None or goal is None: return
    overlay=Image.new('RGBA',im.size)
    d=ImageDraw.Draw(overlay)
    if len(ring)>2:
        d.polygon(ring,fill=(255,184,70,40))
        d.line(ring+[ring[0]],fill=(255,175,57,245),width=2)
        for j in (0,len(ring)//2):
            d.line([origin,ring[j]],fill=(239,168,62,136),width=1)
    d.line([origin,hit],fill=(162,100,31,210),width=3)
    d.line([origin,hit],fill=(255,223,114,255),width=1)
    dot(d,hit,4,GOLD,INK); cross(d,goal,6,TEAL)
    bounds=(vx,vy,vx+round(sc*cam['width']),vy+round(sc*cam['height']))
    visible=overlay.crop(bounds)
    im.paste(visible,(vx,vy),visible)


def spot_panel(d,beam):
    panel_label(d,613,120,'正视标签平面')
    box=(616,148,917,349); d.rounded_rectangle(box,radius=6,fill='#eef4f1')
    if not beam:
        txt(d,(766,245),'等待有效光束',17,MUTED,'normal','mm'); return
    center=np.asarray(beam['plane_center'])
    normal=np.array(beam['plane_normal']); normal/=np.linalg.norm(normal)
    up=np.array([0.,0.,1.])-normal[2]*normal; up/=np.linalg.norm(up)
    right=np.cross(up,normal)
    def coords(pt):
        delta=np.asarray(pt)-center
        return delta@right,delta@up
    def pix(pt):
        x,y=coords(pt)
        return 766+201*x,248-201*y
    d.line((623,248,910,248),fill=LINE); d.line((766,155,766,342),fill=LINE)
    # A 10 cm tick on each axis; the dark square locates the tag center.
    for k in range(-4,5):
        dx=20.1*k; d.line((766+dx,245,766+dx,251),fill='#9baead')
        d.line((763,248+dx,769,248+dx),fill='#9baead')
    d.rectangle((762,244,770,252),fill=INK)
    ring=[pix(p) for p in beam['footprint_ring'] if p is not None]
    if len(ring)>2: d.line(ring+[ring[0]],fill=AMBER,width=2)
    dot(d,pix(beam['hit']),5,GOLD,AMBER); cross(d,pix(beam['desired_point']),7,TEAL)
    txt(d,(621,336),'每格 10 cm',13,MUTED)
    a,b=coords(beam['desired_point'])
    row(d,381,'指定点  右 / 上',f'{a*100:+.0f} / {b*100:+.0f} cm',TEAL)
    row(d,432,'灯轴落点误差',numeric(100*beam['position_error_m'])+' cm')


def tracking_panel(im,d,r,debug):
    panel_label(d,613,120,'灯头相机  ·  AprilTag 检测')
    live_tag(im,d,r,debug)
    row(d,340,'灯杆升高',numeric(100*r['joints']['lift_joint'],'.1f')+' cm')
    row(d,388,'底盘线速度',numeric(r['odom']['v'])+' m/s')
    aim=r['aim'] or {}
    row(d,436,'灯头指向误差',numeric(math.degrees(aim['pointing_error_rad']),'.2f')+' deg' if aim.get('valid') else '—',TEAL)


def orbit_panel(d,stage,r,trace,idx):
    panel_label(d,613,120,'底盘轨迹  ·  俯视')
    tag=(3.,-1.4) if stage=='05B' else (3.,.6)
    obs={'05A':(1.12,-.72,.30,.30),'05B':(1.,-1.4,.30,.30)}.get(stage)
    plan(d,(615,149,917,297),trace,idx,tag,obs)
    aim,orb,guard=(r[k] or {} for k in ('aim','orbit','guard'))
    aim_text=numeric(math.degrees(aim['pointing_error_rad']),'.1f')+' deg' if aim.get('valid') else '—'
    if stage=='05A':
        state=guard.get('state')
        row(d,322,'雷达保护',{'slowing':'SLOW','stopped':'STOP','clear':'CLEAR'}.get(state,'—'),AMBER if state=='slowing' else RED if state=='stopped' else TEAL)
        row(d,359,'前方可用距离',numeric(guard.get('clearance_m'))+' m')
        row(d,399,'输出线速度',numeric(guard.get('output_linear_mps'))+' m/s')
        row(d,441,'灯头指向误差',aim_text,TEAL)
    else:
        if stage=='04B':
            row(d,333,'累计绕行角度',numeric(math.degrees(orb.get('progress_rad',0)),'.1f')+' deg')
            radius=orb.get('measured_radius_m')
            row(d,385,'距标签半径',numeric(radius)+' m' if radius and radius>0 else '—')
        else:
            row(d,333,'底盘线速度',numeric(r['odom']['v'])+' m/s')
            row(d,385,'标签是否可见','YES' if (r['target'] or {}).get('valid') else 'NO',TEAL)
        row(d,437,'灯头指向误差',aim_text,TEAL)


def headline(stage,r):
    if stage in EVENTS: return EVENTS[stage][r['part']]
    state=(r['orbit'] or {}).get('state','idle')
    if stage=='05A':
        guard=(r['guard'] or {}).get('state')
        if guard=='stopped': return '障碍进入停车距离，底盘锁定停车'
        if guard=='slowing': return '雷达检测到近处障碍，限制底盘速度'
    if stage=='05B':
        if r['part']=='stop': return '绕过障碍，到达正面弧段终点'
        if r['part']=='move': return 'Nav2 沿正面安全路径绕开障碍'
    return STATES.get(state,'执行有限角度绕行')


def render(stage):
    directory=HERE/'recordings'/stage
    record=json.loads((directory/'record.json').read_text())
    rows=record['frames']; stamps=[r['t'] for r in rows]
    limit=90 if stage in ('04B','05A','05B') else 78
    # Uniform sampling in simulator time, retaining each observed transition.
    indexes={min(len(rows)-1,bisect.bisect_left(stamps,t)) for t in np.linspace(stamps[0],stamps[-1],min(limit,len(rows)))}
    for i in range(1,len(rows)):
        if rows[i]['part']!=rows[i-1]['part']: indexes.add(i)
    indexes=sorted(indexes)
    video=images(directory/'camera.avi',indexes)
    debug=images(directory/'tag_view.avi',indexes) if stage=='04A' else {}
    centers=cube_centers(video) if stage=='01' else None
    trace=[(r['odom']['x'],r['odom']['y'],r['odom']['yaw']) for r in rows] if stage in ('04B','05A','05B') else None
    output=[]
    for idx in indexes:
        r=rows[idx]; elapsed=r['t']-stamps[0]; frac=elapsed/(stamps[-1]-stamps[0])
        source='仿真相机 + 光束投影' if stage=='06B' else 'Gazebo 仿真相机实录'
        im,d=sheet(stage,source)
        card(d,(24,95,586,478)); card(d,(597,95,936,478))
        left_title={'01':'Gazebo 测试相机','03':'机器人相机  ·  原始检测叠图','06B':'场景相机  ·  叠加实测几何光束'}.get(stage,'Gazebo 场景相机')
        panel_label(d,41,120,left_title)
        viewport=fit_picture(im,video[idx],(39,145,571,462),'#e4e8e5')
        if stage=='01': simulator_panel(d,r,idx,centers)
        elif stage=='02': motor_panel(d,r)
        elif stage=='03': vision_panel(im,d,r,video[idx])
        elif stage=='04A': tracking_panel(im,d,r,debug[idx])
        elif stage=='06B':
            project_beam(im,r['beam'],record['observer'],viewport)
            spot_panel(d,r['beam'])
        else: orbit_panel(d,stage,r,trace,idx)
        footer(d,headline(stage,r),f'SIM  +{elapsed:05.1f} s',frac,NOTES[stage])
        output.append(im)
    # Preserve relative timing, with brief holds on the first and final observations.
    seconds=4.0 if stage=='01' else 8. if stage in ('02','03','04A','06B') else 11.
    durations=[max(30,int(round(100*(stamps[b]-stamps[a])/(stamps[-1]-stamps[0])*seconds))*10)
               for a,b in zip(indexes,indexes[1:])]
    durations[0]+=350
    encode(stage,output,durations+[1350])


if __name__=='__main__':
    for name in sys.argv[1:] or ('01','02','03','04A','04B','05A','05B','06B'): render(name)
