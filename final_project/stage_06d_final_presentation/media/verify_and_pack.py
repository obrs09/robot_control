"""Check the stage events, decode every exported frame, and package the GIFs."""
import hashlib
import json
import math
import zipfile

import cv2
import numpy as np
from PIL import Image

from experiments import REHEARSAL, RUN, read_csv
from graphics import HERE, OUT, STAGES, W, H, gif_path

NOTES={
    '01':'测试相机记录蓝色方块下落，同时显示仿真时钟和 ROS 消息。',
    '02':'键盘驱动底盘前进、转向，灯杆和云台执行三关节运动并回位。',
    '03':'机器人相机识别、定位 AprilTag，并在标签离开和返回视野时更新状态。',
    '04A':'原地升降和底盘移动时，灯头自动调整水平角、俯仰角。',
    '04B':'底盘在单面标签正面执行 20° 有限绕行，灯头持续跟踪。',
    '05A':'雷达检测近处障碍后限制速度，最后锁定停车。',
    '05B':'Nav2 在标签正面绕过障碍并抵达 50° 请求弧段的终点。',
    '06A':'按执行顺序回放 12 种场景的 36 次试验，分别标出到达终点与预期停车。',
    '06B':'在标签中心和两侧指定照明点，显示灯轴、光束截面、几何落点与误差。',
    '06C':'对比优化前后移动和升降的照明落点误差，展示正式试验的曲线和平均 RMS。',
    '06D':'回放原地升降、绕障升降和感知中断停车，配以最终报告页面和验收结果。',
}


def require(condition,message):
    if not condition: raise ValueError(message)


def camera_check(stage):
    directory=HERE/'recordings'/stage
    data=json.loads((directory/'record.json').read_text())
    rows=data['frames']
    require(data['headless'] and not data['cleanup_survivors'],stage+' capture cleanup')
    timestamps=[r['t'] for r in rows]
    require(all(a<b for a,b in zip(timestamps,timestamps[1:])),stage+' non-monotonic stamps')
    cap=cv2.VideoCapture(str(directory/'camera.avi')); signatures=set()
    try:
        require(round(cap.get(cv2.CAP_PROP_FRAME_COUNT))==len(rows),stage+' image/metadata length')
        for i in np.unique(np.linspace(0,len(rows)-1,min(30,len(rows)),dtype=int)):
            cap.set(cv2.CAP_PROP_POS_FRAMES,int(i))
            ok,raw=cap.read()
            require(ok and np.ptp(raw)>40,stage+' empty source')
            signatures.add(hashlib.sha256(cv2.resize(raw,(96,64),interpolation=cv2.INTER_AREA).tobytes()).digest())
    finally:
        cap.release()
    require(len(signatures)>=3,stage+' lacks changing camera content')
    if stage=='01':
        require(len({r['chatter'] for r in rows})>=2 and rows[-1]['clock_count']>rows[0]['clock_count'],'ROS talker/clock')
    elif stage=='02':
        require(max(r['odom']['x'] for r in rows)>.15 and max(abs(r['odom']['yaw']) for r in rows)>.15,'keyboard movement')
        for key,minimum in [('lift_joint',.25),('pan_joint',.75),('tilt_joint',.35)]:
            require(max(r['joints'][key] for r in rows)>minimum and abs(rows[-1]['joints'][key])<.02,'joint '+key)
    elif stage=='03':
        require(any(r['part']=='lost' and not r['target']['valid'] for r in rows)
                and rows[-1]['target']['valid'] and rows[-1]['target']['tag_id']==0,'loss/reacquisition')
        require(any(r['part']=='offset' and r['target']['valid'] and r['target']['bearing_rad']>.1 for r in rows),'relative pose')
    elif stage=='04A':
        require(max(r['joints']['lift_joint'] for r in rows)>.25 and max(r['odom']['x'] for r in rows)>.40
                and all(r['aim']['valid'] for r in rows) and sum(r['debug_ok'] for r in rows)>.9*len(rows),'tracking during motion')
    elif stage in ('04B','05B'):
        sweep=20 if stage=='04B' else 50
        require(rows[-1]['orbit']['success'] and abs(math.degrees(rows[-1]['orbit']['progress_rad'])-sweep)<3,stage+' finite arc')
        require(all(abs(math.degrees(r['orbit']['front_angle_rad']))<65 and r['target']['valid'] for r in rows),stage+' front visibility')
        if stage=='05B':
            radii=[math.hypot(r['odom']['x']-3,r['odom']['y']+1.4) for r in rows if r['orbit']['state']=='orbiting']
            require(max(radii)>2.65,'Nav2 detour away from nominal radius')
    elif stage=='05A':
        states={r['guard']['state'] for r in rows}
        require({'clear','slowing','stopped'}<=states and rows[-1]['guard']['stop_latched'] and
                abs(rows[-1]['guard']['output_linear_mps'])<.001,'LiDAR slow and latched stop')
    elif stage=='06B':
        def offset(part):
            beam=next(r['beam'] for r in reversed(rows) if r['part']==part and r['beam'])
            return np.array(beam['desired_point'])-beam['plane_center']
        require(np.linalg.norm(offset('center'))<.01 and offset('right_up')[1]<-.12 and
                offset('left_down')[1]>.10 and rows[-1]['joints']['lift_joint']>.23,'beam target and lift')
        require(any(len(r['beam'].get('footprint_ring') or [])>=12 for r in rows),'beam intersection ring')
    return {'source':'gazebo_camera','camera_topic':data['topic'],'source_frames':len(rows),
            'sim_seconds':round(timestamps[-1]-timestamps[0],3),'sampled_distinct_camera_images':len(signatures)}


def experiment_check(stage):
    if stage=='06A':
        rows=read_csv(RUN/'summary.csv')
        require(len(rows)==36 and len({r['case'] for r in rows})==12 and all(r['passed']=='True' for r in rows),'6A outcomes')
        require(sum(r['outcome']=='reached_goal' for r in rows)==21 and sum(r['outcome']=='expected_stop' for r in rows)==15,'6A split')
        return {'source':'formal_trials','trials':len(rows)}
    if stage=='06C':
        rows=read_csv(HERE.parent/'output/tracking_comparison.csv')
        require(len(rows)==8,'6C paired trials')
        for case in ('orbit_lift','static_lift'):
            a,b=[np.mean([float(r['rms_cm']) for r in rows if r['scenario']==case and r['mode']==m]) for m in ('baseline','optimized')]
            require(a>b>0,'6C RMS '+case)
        return {'source':'formal_comparison','trials':len(rows)}
    summary=json.loads((REHEARSAL/'summary.json').read_text())
    require(summary['completed']==3 and summary['checks_passed']==summary['checks_total']==123 and
            all(t['success'] for t in summary['trials']),'6D rehearsal')
    return {'source':'final_rehearsal_and_report','chapters':3,'checks_passed':123}


def decode(stage):
    f=gif_path(stage); views=[]; times=[]; distinct=set()
    with Image.open(f) as gif:
        require(gif.format=='GIF' and gif.size==(W,H) and gif.info['loop']==0,stage+' GIF header')
        frames=gif.n_frames; pick={0,frames//3,2*frames//3,frames-1}
        require(frames>=15,stage+' missing motion')
        for i in range(frames):
            gif.seek(i); gif.load(); duration=gif.info.get('duration',0); times.append(duration)
            require(duration>0,stage+' frame delay')
            rgb=gif.convert('RGB')
            small=rgb.resize((96,58),Image.BOX)
            signature=hashlib.sha256(small.tobytes()).digest()
            distinct.add(signature)
            if i in pick: views.append(rgb.resize((320,192),Image.LANCZOS))
        require(len(distinct)>=10 and sum(times)>=4500,stage+' frozen or short GIF')
    return {'gif_frames':frames,'playback_seconds':round(sum(times)/1000,2),'bytes':f.stat().st_size,
            'sha256':hashlib.sha256(f.read_bytes()).hexdigest()},views


def main():
    qa=HERE/'qa'; qa.mkdir(exist_ok=True)
    result={}; views={}
    for stage in STAGES:
        evidence=experiment_check(stage) if stage in ('06A','06C','06D') else camera_check(stage)
        detail,views[stage]=decode(stage)
        result[stage]=dict(evidence,**detail)
        print(stage,detail['gif_frames'],detail['playback_seconds'],'s',flush=True)
    for group,stages in enumerate([list(STAGES)[:4],list(STAGES)[4:8],list(STAGES)[8:]]):
        sheet=Image.new('RGB',(1280,192*len(stages)),'white')
        for i,key in enumerate(stages):
            for j,pic in enumerate(views[key]): sheet.paste(pic,(j*320,i*192))
        sheet.save(qa/f'contact-{group+1}.jpg',quality=90)
    (qa/'verification.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf-8')
    lines=['# 移动照明机器人 · 分阶段 GIF','',
           '11 张动画均可独立循环播放。相机片段来自无窗口 Gazebo 仿真，角落里的 SIM 是片段内经过的仿真时间。为便于演示，动画调整了播放速度。',
           '', '| 阶段 | 动画 | 来源 | 时长 |','|---|---|---|---:|']
    for stage,(_,title,_) in STAGES.items():
        source={'06A':'正式试验记录','06C':'正式对照试验','06D':'最终复演和报告页面','06B':'仿真相机与几何光束投影'}.get(stage,'仿真相机实录')
        lines.append(f"| {stage} | [{title}]({gif_path(stage).name}) | {source} | {result[stage]['playback_seconds']:.1f} 秒 |")
    lines+=['','## 各阶段内容','']
    lines += ['- **'+stage+'**　'+NOTES[stage] for stage in STAGES]
    lines+=['','6B 使用灯轴与目标平面的几何交点和光束截面表示照明位置。6C 的折线取第 1 次重复，均方根误差为两次重复的平均值。6D 为单独归档的最终复演。','']
    index=OUT/'README.md'; index.write_text('\n'.join(lines),encoding='utf-8')
    folder=OUT.parent; dest=folder/'Mobile_Lighting_Robot_Stage_GIFs.zip'; tmp=dest.with_suffix('.zip.tmp')
    files=[index]+[gif_path(s) for s in STAGES]
    with zipfile.ZipFile(tmp,'w',zipfile.ZIP_STORED) as archive:
        for p in files: archive.write(p,p.name)
    with zipfile.ZipFile(tmp) as archive:
        require(not archive.testzip() and archive.namelist()==[p.name for p in files],'ZIP integrity')
        for p in files:
            require(hashlib.sha256(archive.read(p.name)).digest()==hashlib.sha256(p.read_bytes()).digest(),'ZIP content '+p.name)
    tmp.replace(dest)
    print(dest.name,round(dest.stat().st_size/1048576,2),'MiB',flush=True)


if __name__=='__main__': main()
