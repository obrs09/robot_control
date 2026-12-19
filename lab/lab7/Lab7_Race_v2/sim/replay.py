#!/usr/bin/env python3
"""Replay the field run, vacuum cycles, blind stacking, unloading and stereo inputs."""
import argparse
import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from run import ROOT, render_stereo_pair
from lab6_vision.components import component_candidates
from lab7_competition.course import Course
from lab7_competition.route import route_points
from lab7_competition.stereo import table_matches
from scene import arm_frame, build_scene

PAPER='#f5f3eb'
INK='#192f32'
SUB='#52676a'
TEAL='#177571'
GOLD='#d68e30'
RULE='#d6dcd3'
ACCENTS={'a':'#21857c','b':'#bc673e','c':'#537db1'}


def font(size,bold=False):
    candidates=['C:/Windows/Fonts/segoeuib.ttf' if bold else 'C:/Windows/Fonts/segoeui.ttf',
                '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf' if bold else '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf']
    for path in candidates:
        if Path(path).is_file():
            return ImageFont.truetype(path,size=size)
    return ImageFont.load_default(size=size)


F={k:font(k) for k in (12,14,16,18,20)}
B={k:font(k,True) for k in (12,14,16,18,22,25,32,36)}


def timestamp(t):
    return f'{int(t)//60:02}:{int(t)%60:02}'


def label(d,xy,s,size=14,color=INK,bold=False):
    d.text(xy,str(s),font=(B if bold else F)[size],fill=color,anchor='lt')


class Replay:
    def __init__(self,run):
        self.result=json.loads((run/'result.json').read_text())
        self.course=Course(run/'course.yaml',base_only=self.result.get('base_only',False))
        self.events=json.loads((run/'events.json').read_text())
        self.route_starts = [e for e in self.events if e['event']=='route_step_start']
        self.tag_checks = [e for e in self.events if e['event']=='route_tag_confirmed']
        self.steps=json.loads((run/'arm_steps.json').read_text())
        with np.load(run/'trace.npz') as f:
            self.trace={key:f[key] for key in f.files}
        self.times=self.trace['time']
        self.model=mj.MjModel.from_xml_string(build_scene(self.course,self.result['seed']))
        self.data=mj.MjData(self.model)
        wood = [(0.72,0.42,0.24,1), (0.94,0.75,0.50,1),
                (0.47,0.27,0.16,1), (0.79,0.54,0.32,1)]
        self.block_colors = {self.model.geom(f'{name}_{i}_block').id: color
                             for name in self.course.stations if not self.course.base_only for i,color in enumerate(wood)}
        self.cam=mj.Renderer(self.model,height=480,width=720)
        self.cam.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
        self.i=0

    def at(self,t):
        self.i=int(np.clip(np.searchsorted(self.times,t),0,len(self.times)-1))
        self.data.qpos[:]=self.trace['qpos'][self.i]
        mj.mj_forward(self.model,self.data)

    def render(self,camera,size,distinguish_blocks=False):
        self.cam.update_scene(self.data,camera=camera)
        if distinguish_blocks:
            for geom in self.cam.scene.geoms[:self.cam.scene.ngeom]:
                if geom.objtype == mj.mjtObj.mjOBJ_GEOM and geom.objid in self.block_colors:
                    geom.rgba[:] = self.block_colors[geom.objid]
        return Image.fromarray(self.cam.render()).resize(size,Image.Resampling.LANCZOS)

    def staging_view(self, t):
        self.at(t)
        im = self.heading('Three arms build three stacks', 'START SIGNAL  /  BLIND STACKING')
        draw = ImageDraw.Draw(im)
        for col,name in enumerate(self.course.order):
            x = 20+255*col
            staged = sum(e['event']=='staged' and e['station']==name
                         and e['t']<=self.times[self.i] for e in self.events)
            label(draw,(x,82),'Station '+name.upper(),16,INK,True)
            label(draw,(x+131,84),f'{staged} / 4 layers',14,TEAL,True)
            im.paste(self.render(name+'_close',(244,162),distinguish_blocks=True),(x,106))
            cam = name+'_stack' if self.course.stations[name]['stage_at_start'] else name+'_close'
            im.paste(self.render(cam,(244,163),distinguish_blocks=True),(x,277))
        label(draw,(20,451),'Observer views  /  Wood tones identify individual blocks',14,SUB)
        label(draw,(623,451),'Sim time   '+timestamp(t-self.times[0]),14,SUB)
        return im

    def unstack_view(self,t,name,item):
        self.at(t)
        frame = self.heading('Unload the stack from the top', 'DOCKED  /  STATION '+name.upper())
        d = ImageDraw.Draw(frame)
        frame.paste(self.render(name+'_stack',(491,327),distinguish_blocks=True),(20,85))
        frame.paste(self.render(name+'_exit',(250,166),distinguish_blocks=True),(530,85))
        label(d,(530,263),'Chute and vehicle',14,SUB)
        label(d,(530,301),f"Layer {item['layer']}  /  {item['item_id'].upper()}",22,INK,True)
        label(d,(530,342),f"Pickup TCP Z   {item['pick_tcp_m'][2]*1000:.1f} mm",16,TEAL,True)
        label(d,(530,385),'Source: recorded stack',14,SUB)
        step = str(self.trace['step'][self.i]).replace('_',' ').capitalize()
        label(d,(20,439),step,18,INK,True)
        label(d,(575,443),'Sim time   '+timestamp(t-self.times[0]),14,SUB)
        return frame

    def stereo_views(self, name, t, renderer):
        self.at(t)
        st = self.course.stations[name]
        images, cameras = render_stereo_pair(self.model, self.data, renderer, name, arm_frame(st), st)
        matches = table_matches(*images, cameras, st)
        masks = [component_candidates(image, st['dark_threshold'])[1] for image in images]
        colors = ['#ffdc60', '#5dd9ed', '#ffa17d', '#bbed76']
        frames = []
        for kind, pair in [('Camera image', [im[:, :, ::-1] for im in images]),
                           ('Threshold mask', masks)]:
            frame = self.heading('Stereo table detection', 'WORKSTATION ' + name.upper())
            draw = ImageDraw.Draw(frame)
            for side, (array, x0) in enumerate(zip(pair, (20, 410))):
                label(draw, (x0, 85), ('Left' if side == 0 else 'Right') + '  /  ' + kind, 14, SUB, True)
                pane = Image.fromarray(array).convert('RGB').resize((370, 278), Image.Resampling.LANCZOS)
                overlay = ImageDraw.Draw(pane)
                for i, match in enumerate(matches):
                    u, v = match[1+side]
                    x, y = u * pane.width / array.shape[1], v * pane.height / array.shape[0]
                    color = colors[i % len(colors)]
                    overlay.ellipse((x-8, y-8, x+8, y+8), outline=color, width=2)
                    overlay.text((x+8, y-15), str(i+1), font=B[16], fill=color,
                                 stroke_width=2, stroke_fill='#253031')
                frame.paste(pane, (x0, 108))
            count = len(matches)
            label(draw, (20, 405), f'{count} stereo ' + ('match' if count == 1 else 'matches'), 22, INK, True)
            label(draw, (20, 445), 'Gray region is outside the two station cameras.' if st['stage_at_start'] else 'Numbers pair corresponding image centroids.', 14, SUB)
            label(draw, (635, 445), 'Sim time  ' + timestamp(self.times[self.i]), 14, SUB)
            frames.append(frame)
        return frames

    def cart_view(self,top=False):
        cam=mj.MjvCamera()
        cam.lookat[:]=self.data.body('cart').xpos+[0,0,.09]
        cam.distance=.60 if top else .89
        cam.elevation=-83 if top else -34
        cam.azimuth=55
        return cam

    def heading(self,title,subtitle):
        im=Image.new('RGB',(800,476),PAPER)
        d=ImageDraw.Draw(im)
        label(d,(22,13),subtitle,12,TEAL,True)
        label(d,(20,32),title,25,INK,True)
        label(d,(647,30),'MuJoCo  /  Lab 7',14,SUB)
        d.line((20,72,780,72),fill=RULE,width=1)
        return im

    def map_panel(self,im):
        d=ImageDraw.Draw(im)
        course=self.course
        lo,hi=course.bounds[:2],course.bounds[2:]
        scale=min(475/(hi[0]-lo[0]),333/(hi[1]-lo[1]))
        def px(xy):
            return tuple(np.rint([29+(xy[0]-lo[0])*scale,430-(xy[1]-lo[1])*scale]).astype(int))
        a,b=px([lo[0],hi[1]]),px([hi[0],lo[1]])
        d.rectangle([a,b],fill='#e9ede5',outline='#b7c7bc',width=2)
        for x in np.arange(math.ceil(lo[0]),hi[0],1.):
            d.line([px([x,lo[1]]),px([x,hi[1]])],fill='#dbe3d8',width=1)
        for y in np.arange(math.ceil(lo[1]),hi[1],1.):
            d.line([px([lo[0],y]),px([hi[0],y])],fill='#dbe3d8',width=1)
        colors=course.map.get('wall_colors',['#677e7b']*len(course.walls))
        for (x0,y0,x1,y1),color in zip(course.walls,colors):
            d.rectangle([px([x0,y1]),px([x1,y0])],fill=color)
        if course.route:
            for leg in course.route.legs:
                points = [px(point) for point in route_points(leg)]
                if len(points) > 1:
                    d.line(points,fill='#aabbbb',width=3)
            for tag,pose in course.mobile.get('tag_world_poses',{}).items():
                if np.all(lo<=pose[:2]) and np.all(pose[:2]<=hi):
                    x,y=px(pose[:2])
                    d.rectangle((x-4,y-4,x+4,y+4),fill='#7a498c')
                    label(d,(x+6,y-6),str(tag),12,'#784684',True)
        d.line([px(q) for q in course.line],fill=INK,width=3)
        x,y=px(course.line.mean(axis=0))
        label(d,(x-16,y-17),'Finish',12,INK,True)
        seen={}
        for e in self.events:
            if e['t']<=self.times[self.i] and e['event']=='received':
                seen[e['station']]=e['count']
        for station,st in course.stations.items():
            x,y=px(st['dock_pose'][:2])
            color=ACCENTS.get(station,TEAL)
            d.ellipse((x-12,y-12,x+12,y+12),fill=color)
            d.text((x,y-1),station.upper(),font=B[14],anchor='mm',fill='white')
        path=self.trace['qpos'][:self.i+1:8,:2]
        if len(path)>1:
            d.line([px(q) for q in path]+[px(self.data.qpos[:2])],fill=TEAL,width=3)
        x,y=px(self.data.qpos[:2])
        yaw=self.data.qpos[2]
        d.ellipse([x-8,y-8,x+8,y+8],fill=GOLD,outline=INK,width=2)
        d.line([x,y,x+10*math.cos(yaw),y-10*math.sin(yaw)],fill=INK,width=2)
        label(d,(28,448),'Recorded vehicle path',12,TEAL,True)
        d.line([337,455,337+scale,455],fill=SUB,width=2)
        label(d,(344,439),'1 m',12,SUB)
        return seen

    def overview(self,t):
        self.at(t)
        tr,i=self.trace,self.i
        title='Base-only route test' if self.course.base_only else ('Distance, turns and loading stops' if self.course.route else 'Three-station collection')
        im=self.heading(title,'FIELD RUN    /    MOBILE ROBOT')
        seen=self.map_panel(im)
        d=ImageDraw.Draw(im)
        st=str(tr['station'][i])
        docked=tr['phase'][i] in ('WAIT_STAGE','TRANSFER','ACQUIRE','RECEIPT') and st
        near_finish=not st and tr['cargo'][i]>0
        im.paste(self.render(st+'_close' if docked else self.cart_view(top=near_finish),(256,170)),(523,89))
        if self.course.base_only:
            docked_stations = [e['station'].upper() for e in self.events if e['event']=='docked' and e['t']<=self.times[i]]
            label(d,(523,274),'CONFIRMED DOCKS',12,SUB,True)
            label(d,(522,294),'   '.join(docked_stations) or 'En route',25,INK,True)
        else:
            label(d,(523,274),'ON BOARD',12,SUB,True)
            label(d,(522,294),f"{int(tr['cargo'][i])} / 12",32,INK,True)
            for j,station in enumerate(self.course.order):
                x=523+j*83
                label(d,(x,346),station.upper(),14,ACCENTS.get(station,TEAL),True)
                for k in range(4):
                    d.rectangle((x+k*13,369,x+k*13+9,375),fill=ACCENTS.get(station,TEAL) if k<seen.get(station,0) else RULE)
        d.line((523,393,778,393),fill=RULE)
        phase=str(tr['phase'][i])
        desc={'DRIVE':'Driving','SETTLE':'Settling','BASE_HOLD':'Holding at dock','WAIT_STAGE':'Waiting for staged blocks','ACQUIRE':'Stereo target','TRANSFER':'Vacuum transfer',
              'RECEIPT':'Checking cargo','FINISHED':'Finish crossed'}.get(phase,phase.title())
        if self.course.route and phase=='ACQUIRE' and st and self.course.stations[st]['stage_at_start'] and not self.course.stations[st].get('stage_until_docked'):
            desc='Picking from stack'
        if self.course.route and phase=='DRIVE':
            step = next((e for e in reversed(self.route_starts) if e['t']<=self.times[i]),None)
            if step:
                cmd,val=step['command'],step['value']
                if cmd=='forward_m':
                    desc=f'Forward {val:.2f} m'
                elif cmd=='drive_path':
                    desc='Follow checked waypoints'
                elif cmd=='turn_deg':
                    side='left' if val>=0 else 'right'
                    desc=f'Turn {side} {abs(val):g}°'
                elif cmd=='wait_tag':
                    desc=f'Wait for Tag {val}'
                elif cmd=='dock':
                    desc='Dock and hold' if self.course.base_only else 'Dock and load'
                else:
                    desc='Stop at finish'
        label(d,(523,404),desc+(' / '+st.upper() if st else ''),16,INK,True)
        if self.course.route:
            checks=[e['tag'] for e in self.tag_checks if e['t']<=self.times[i]]
            label(d,(523,438),'Tag checks  '+(', '.join(checks) or '—'),14,SUB)
        label(d,(690 if self.course.route else 523,438),'Time  '+timestamp(t-self.times[0]),14,SUB)
        return im

    def cycle(self,t,name):
        self.at(t)
        im=self.heading('One vacuum pick and release','WORKSTATION '+name.upper()+'    /    ARM CYCLE')
        d=ImageDraw.Draw(im)
        im.paste(self.render(name+'_close',(512,341)),(19,86))
        staging = self.course.stations[name]['stage_at_start']
        cam = name+'_stack' if staging else name+'_L'
        im.paste(self.render(cam,(232,154),distinguish_blocks=staging),(548,86))
        label(d,(548,251),'Observer view of stack' if staging else 'Left station camera',14,SUB)
        label(d,(548,291),'VACUUM',12,SUB,True)
        held=bool(self.trace['held'][self.i])
        label(d,(548,313),'Attached' if held else 'Free',22,TEAL if held else INK,True)
        step=str(self.trace['step'][self.i]).replace('_',' ').capitalize()
        label(d,(22,445),step,16,INK,True)
        last_target = next((e for e in reversed(self.events) if e['event']=='target'
                            and e['station']==name and e['t']<=self.times[self.i]), {})
        from_stack = last_target.get('source')=='stack_memory'
        label(d,(548,399),'Pickup from stack memory' if from_stack else 'Detected from stereo frames',14,SUB)
        label(d,(548,445),'Sim time   '+timestamp(t-self.times[0]),14,SUB)
        return im

    def chute(self,t,name,index,block):
        self.at(t)
        im=self.heading('Through the chute into the cart','WORKSTATION '+name.upper()+'    /    DELIVERY '+str(index)+' OF 4')
        d=ImageDraw.Draw(im)
        scene=self.render(name+'_exit',(518,345))
        # Project the recorded block center onto the unaltered camera image.
        cam=self.model.camera(name+'_exit').id
        v=self.data.cam_xmat[cam].reshape(3,3).T@(self.data.body(block).xpos-self.data.cam_xpos[cam])
        f=(345/2)/math.tan(math.radians(self.model.cam_fovy[cam]/2))
        x,y=259+f*v[0]/-v[2],172.5-f*v[1]/-v[2]
        if v[2]<0 and 12<x<506 and 12<y<333:
            dc=ImageDraw.Draw(scene)
            dc.ellipse([x-10,y-10,x+10,y+10],outline='#ffe26f',width=2)
        im.paste(scene,(20,87))
        im.paste(self.render(self.cart_view(top=True),(223,149)),(557,87))
        label(d,(557,249),'Receiving tray',14,SUB)
        label(d,(557,296),'ON BOARD',12,SUB,True)
        label(d,(555,322),f"{self.trace['cargo'][self.i]} / 12",32,INK,True)
        label(d,(20,449),'Tracked cube',14,TEAL,True)
        label(d,(557,448),'Sim time   '+timestamp(t-self.times[0]),14,SUB)
        return im


def save(frames,path,ms,pause=True):
    # Use a common adaptive palette to avoid per-frame shimmer on the field map.
    thumbs=[f.resize((160,95)) for f in frames[::max(1,len(frames)//32)]]
    strip=Image.new('RGB',(160,95*len(thumbs)))
    for i,im in enumerate(thumbs):
        strip.paste(im,(0,i*95))
    pal=strip.quantize(colors=256)
    indexed=[f.quantize(palette=pal,dither=Image.Dither.NONE) for f in frames]
    durations=[ms]*len(frames)
    if pause:
        durations[-1]+=800
    indexed[0].save(path,save_all=True,append_images=indexed[1:],duration=durations,loop=0,
                    disposal=1,optimize=False)
    print(path,flush=True)


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--run',type=Path,default=ROOT/'runs/competition')
    ap.add_argument('--out',type=Path,default=ROOT/'gifs')
    ap.add_argument('--overview-only',action='store_true',help='render only the vehicle and route replay')
    args=ap.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    r=Replay(args.run)
    try:
        if args.overview_only or r.course.base_only:
            times=np.linspace(r.times[0],r.times[-1],220)
            events=[e['t'] for e in r.route_starts+r.tag_checks]
            times=np.unique(np.r_[times,events])
            name='Lab7_Command_Route.gif' if r.course.route else 'Lab7_Full_Run.gif'
            if r.course.base_only:
                name='Lab7_Base_Only.gif'
            save([r.overview(t) for t in times],args.out/name,85)
            return
        staging = [e['t'] for e in r.events if e['event']=='staged']
        if staging:
            save([r.staging_view(t) for t in np.linspace(r.times[0],max(staging)+.2,96)],
                 args.out/'Lab7_Parallel_Staging.gif',110)
        save([r.overview(t) for t in np.linspace(r.times[0],r.times[-1],220)],args.out/'Lab7_Full_Run.gif',85)
        s=r.course.order[0]
        acquire=next(e['t'] for e in r.events if e['event']=='target' and e['station']==s)
        done=next(e['t'] for e in r.events if e['event']=='received' and e['station']==s and e['t']>acquire)
        save([r.cycle(t,s) for t in np.linspace(acquire-.1,done+.05,130)],args.out/'Lab7_Vacuum_Cycle.gif',85)
        if r.course.stations[s]['target_mode'] == 'stereo':
            stacking = r.course.stations[s]['stage_at_start']
            observed = 'stage_pick' if stacking else 'target'
            last_event = 'staged' if stacking else 'received'
            times = [e['t'] for e in r.events if e['event']==observed and e['station']==s]
            verified = [e['t'] for e in r.events if e['event']==last_event and e['station']==s]
            if verified:
                times.append(verified[-1])
            if times:
                with mj.Renderer(r.model, height=480, width=640) as renderer:
                    views = [frame for t in sorted(set(times)) for frame in r.stereo_views(s, t, renderer)]
                save(views, args.out/'Lab7_Stereo_Detection.gif', 1050)
        if r.course.stations[s]['stage_at_start']:
            items = [e for e in r.events if e['event']=='unstacked' and e['station']==s]
            starts = {e['item_id']:e['t'] for e in r.events if e['event']=='target' and e['station']==s}
            frames = [r.unstack_view(t,s,item) for item in items
                      for t in np.linspace(starts[item['item_id']], item['t'], 42)]
            if frames:
                save(frames,args.out/'Lab7_Blind_Unstack.gif',90)
        s=r.course.order[1]
        releases=[e['t'] for e in r.steps if e['station']==s and e['step']=='release_cube' and e.get('mode','load')=='load']
        frames=[]
        for k,start in enumerate(releases,1):
            j=max(0,int(np.searchsorted(r.times,start)-1))
            while j>0 and not r.trace['held'][j]:
                j-=1
            block=str(r.trace['held'][j])
            if not block.startswith(s+'_'):
                raise RuntimeError(f'Missing held block for release {k} at station {s}')
            for t in np.arange(start-.35,start+1.35,.035):
                frames.append(r.chute(float(t),s,k,block))
        save(frames,args.out/'Lab7_Chute_Delivery.gif',65)
    finally:
        r.cam.close()


if __name__=='__main__':
    main()
