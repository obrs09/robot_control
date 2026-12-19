"""Drawing and GIF encoding shared by camera recordings and experiment replays."""
from functools import lru_cache
from pathlib import Path
import math

import numpy as np
from PIL import Image, ImageDraw, ImageFont


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE.parent / 'output' / 'stage_gifs'
W, H = 960, 576
PAPER, WHITE, INK, MUTED = '#f1f3ef', '#ffffff', '#152d37', '#4d6670'
LINE, TEAL, PALE, AMBER, RED = '#cbd6d4', '#006e69', '#d5eeea', '#a45013', '#ae3e35'
MINT, GOLD, NAVY = '#61e6c5', '#ffbc60', '#172e39'
FONT_DIR = Path('/mnt/c/Windows/Fonts')
STAGES = {
    '01': ('environment', '从物理仿真到 ROS 消息', 'ROS 2 HUMBLE   /   GAZEBO FORTRESS'),
    '02': ('base_and_joints', '键盘行走与灯架三关节控制', 'MOBILE BASE   /   LIFT · PAN · TILT'),
    '03': ('tag_localization', 'AprilTag 识别与相对定位', 'ONBOARD CAMERA   /   TARGET POSE'),
    '04A': ('automatic_aim', '底盘移动、灯杆升降时自动对准', 'VISUAL TRACKING   /   PAN–TILT CONTROL'),
    '04B': ('front_arc', '在单面标签正面自主绕行', 'FINITE ARC   /   CONTINUOUS AIMING'),
    '05A': ('lidar_stop', '激光雷达触发减速与停车', 'LIDAR   /   SPEED CONTROL'),
    '05B': ('nav2_detour', 'Nav2 绕开障碍并抵达弧段终点', 'OBSTACLE AVOIDANCE   /   FINITE ARC'),
    '06A': ('scenario_matrix', '12 种场景的重复实验', 'EVALUATION   /   36 RECORDED TRIALS'),
    '06B': ('beam_and_spot', '让光束照向 AprilTag 旁的指定点', 'LIGHT GEOMETRY   /   TARGET PLANE'),
    '06C': ('tracking_accuracy', '移动与升降时的照明落点误差', 'TRACKING ACCURACY   /   BASELINE AND OPTIMIZED'),
    '06D': ('final_rehearsal', '最终演示的三个实验场景', 'FINAL REHEARSAL   /   PROJECT REPORT'),
}


@lru_cache(maxsize=40)
def font(size, face='normal'):
    name = {'normal': 'msyh.ttc', 'bold': 'msyhbd.ttc', 'mono': 'consola.ttf'}[face]
    return ImageFont.truetype(str(FONT_DIR / name), size)


def txt(d, xy, value, size=17, color=INK, face='normal', anchor='lm'):
    d.text(xy, str(value), fill=color, font=font(size, face), anchor=anchor,
           embedded_color=False)


def sheet(stage, source):
    im = Image.new('RGB', (W,H), PAPER)
    d = ImageDraw.Draw(im)
    _, title, en = STAGES[stage]
    d.rounded_rectangle((24,19,100,77), radius=9, fill=NAVY)
    txt(d,(62,34),'STAGE',12,'#afc6c4','mono','mm')
    txt(d,(62,58),stage,26,WHITE,'mono','mm')
    txt(d,(117,35),en,14,TEAL,'mono')
    txt(d,(115,64),title,30,INK,'bold')
    txt(d,(935,36),'移动照明机器人',16,INK,'bold','rm')
    txt(d,(935,64),source,15,MUTED,'normal','rm')
    return im,d


def card(d, box):
    d.rounded_rectangle(box, radius=10, fill=WHITE, outline=LINE, width=1)


def panel_label(d, x, y, title):
    d.rectangle((x,y-6,x+3,y+7), fill=TEAL)
    txt(d,(x+12,y),title,16,INK,'bold')


def footer(d, title, stamp, fraction, note):
    d.line((24,493,936,493),fill=LINE,width=1)
    txt(d,(26,520),title,22,INK,'bold')
    txt(d,(933,520),stamp,18,TEAL,'mono','rm')
    txt(d,(26,548),note,15,MUTED)
    d.rounded_rectangle((24,566,936,570),radius=2,fill=LINE)
    end=24+int(912*min(1,max(0,fraction)))
    d.rectangle((24,566,end,570),fill=TEAL)


def fit_picture(canvas, picture, box, bg=NAVY):
    x,y,x2,y2=box
    factor=min((x2-x)/picture.width,(y2-y)/picture.height)
    size=(max(1,round(picture.width*factor)),max(1,round(picture.height*factor)))
    px=x+(x2-x-size[0])//2; py=y+(y2-y-size[1])//2
    ImageDraw.Draw(canvas).rectangle(box,fill=bg)
    canvas.paste(picture.resize(size,Image.LANCZOS),(px,py))
    return (px,py,factor)


def row(d,y,label,value,color=INK):
    txt(d,(616,y),label,16,MUTED)
    txt(d,(917,y),value,20,color,'mono','rm')


def dot(d,p,r,color,outline=None):
    x,y=p
    d.ellipse((x-r,y-r,x+r,y+r),fill=color,outline=outline,width=2)


def cross(d,p,r,color):
    x,y=p
    d.line((x-r,y,x+r,y),fill=color,width=3)
    d.line((x,y-r,x,y+r),fill=color,width=3)


def numeric(value,fmt='.2f'):
    if value is None: return '—'
    try:
        if not math.isfinite(float(value)): return '—'
        output=format(float(value),fmt)
        return output.lstrip('-') if float(output)==0. else output
    except (ValueError,TypeError): return '—'


def plan(d,box,trace,index,tag,obstacle=None):
    """Equal-scale overhead plot in odom; axes point right (+x) and up (+y)."""
    x0,y0,x1,y1=box
    bounds=[(x,y) for x,y,_ in trace]+[tag]
    if obstacle: bounds.append(obstacle[:2])
    xs,ys=zip(*bounds)
    mx,my=(min(xs)+max(xs))/2,(min(ys)+max(ys))/2
    scale=min((x1-x0-32)/max(.8,max(xs)-min(xs)),(y1-y0-32)/max(.8,max(ys)-min(ys)))
    def pixel(x,y): return ((x0+x1)/2+(x-mx)*scale,(y0+y1)/2-(y-my)*scale)
    d.rounded_rectangle(box,radius=6,fill='#edf4f2')
    for x in range(math.floor(min(xs)),math.ceil(max(xs))+1):
        px,_=pixel(x,my)
        if x0+5<px<x1-5: d.line((px,y0+4,px,y1-4),fill='#d8e4df')
    for y in range(math.floor(min(ys)),math.ceil(max(ys))+1):
        _,py=pixel(mx,y)
        if y0+5<py<y1-5: d.line((x0+4,py,x1-4,py),fill='#d8e4df')
    if obstacle:
        x,y,wx,wy=obstacle
        d.rectangle((*pixel(x-wx/2,y+wy/2),*pixel(x+wx/2,y-wy/2)),fill='#d18a60',outline=AMBER,width=2)
    tx,ty=pixel(*tag)
    d.line((tx,ty-8,tx,ty+8),fill=INK,width=4)
    d.line((tx-4,ty-5,tx-4,ty+5),fill=INK,width=2)
    path=[pixel(x,y) for x,y,_ in trace[:index+1]]
    if len(path)>1: d.line(path,fill=TEAL,width=3)
    dot(d,path[0],4,WHITE,TEAL)
    x,y,yaw=trace[index]; p=pixel(x,y)
    d.polygon([(p[0]+r*math.cos(a),p[1]-r*math.sin(a)) for r,a in [(8,yaw),(5,yaw+2.55),(5,yaw-2.55)]],fill=TEAL)


def gif_path(stage):
    return OUT/(stage+'_'+STAGES[stage][0]+'.gif')


def encode(stage, frames, durations):
    """Build one palette from frames across the clip, including all UI colors."""
    OUT.mkdir(parents=True,exist_ok=True)
    choices=np.unique(np.linspace(0,len(frames)-1,min(24,len(frames)),dtype=int))
    mosaic=Image.new('RGB',(240*6,144*((len(choices)+5)//6)),PAPER)
    for j,k in enumerate(choices):
        mosaic.paste(frames[k].resize((240,144),Image.BILINEAR),(240*(j%6),144*(j//6)))
    palette=mosaic.quantize(colors=256,method=Image.MEDIANCUT,dither=Image.NONE)
    indexed=[f.quantize(palette=palette,dither=Image.NONE) for f in frames]
    file=gif_path(stage)
    tmp=file.with_suffix('.gif.tmp')
    indexed[0].save(tmp,format='GIF',save_all=True,append_images=indexed[1:],loop=0,
                    duration=durations,optimize=False,disposal=1)
    tmp.replace(file)
    print(stage,file.name,len(frames),'frames',round(file.stat().st_size/1048576,2),'MiB',flush=True)
