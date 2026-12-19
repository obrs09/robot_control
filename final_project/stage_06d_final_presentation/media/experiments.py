"""Animated views of the archived, unchanged 6A, 6C and 6D experiment records."""
import csv
import json
from collections import Counter

import numpy as np
from PIL import Image

from graphics import (HERE,ROOT,TEAL,INK,MUTED,AMBER,LINE,PALE,WHITE,RED,card,
                      dot,encode,fit_picture,footer,panel_label,plan,sheet,txt)

RUN = ROOT/'stage_06_evaluation/artifacts/runs/20261106-114323-075a88'
VAL = ROOT/'stage_06c_tracking_optimization/artifacts/validation'
REHEARSAL = HERE.parent/'artifacts/rehearsal-final'
PHASES = {'static_lift':('lift_up','lift_down'), 'orbit_lift':('navigation','injected')}
CASES = {
    'clear_default':'空场标准绕行','clear_slow':'空场低速绕行','clear_radius':'增大绕行半径',
    'static_obstacle':'固定障碍','shifted_obstacle':'改变障碍位置','dynamic_obstacle':'途中加入障碍',
    'lift_detour':'绕障时升降','blocked_sector':'正面扇区封堵','tag_loss':'标签丢失',
    'scan_loss':'雷达数据中断','manual_takeover':'键盘接管','emergency_stop':'紧急停止',
}


def read_csv(file):
    with file.open(encoding='utf-8-sig',newline='') as stream: return list(csv.DictReader(stream))


def metric(d,x,y,label,value,color=TEAL):
    txt(d,(x,y),label,16,MUTED)
    txt(d,(x,y+36),value,33,color,'mono')


def matrix():
    rows=read_csv(RUN/'summary.csv')
    assert len(rows)==36 and all(r['passed']=='True' for r in rows)
    cases=list(dict.fromkeys(r['case'] for r in rows))
    frames=[]
    for n in range(len(rows)+1):
        im,d=sheet('06A','正式实验数据回放')
        card(d,(24,95,571,478)); card(d,(585,95,936,478))
        panel_label(d,42,119,'逐次验收记录')
        for rep,x in enumerate((310,401,492),1): txt(d,(x,148),f'第 {rep} 次',15,MUTED,'normal','mm')
        done={(r['case'],int(r['repeat'])):r for r in rows[:n]}
        for j,key in enumerate(cases):
            y=174+25*j
            active=n and rows[n-1]['case']==key
            if active: d.rounded_rectangle((36,y-12,558,y+12),radius=6,fill='#e6f2ed')
            txt(d,(46,y),CASES[key],16,INK,'bold' if active else 'normal')
            for rep,x in enumerate((310,401,492),1):
                result=done.get((key,rep))
                color=(TEAL if result['outcome']=='reached_goal' else AMBER) if result else None
                dot(d,(x,y),7,color,color or LINE)
                if result and result is rows[n-1]:
                    d.ellipse((x-11,y-11,x+11,y+11),outline=color,width=2)
        panel_label(d,604,119,'累计结果')
        counts=Counter(r['outcome'] for r in rows[:n])
        metric(d,610,166,'按预期通过',f'{n:02d} / {len(rows)}')
        dot(d,(617,252),6,TEAL); txt(d,(634,252),'到达绕行终点',17); txt(d,(905,252),counts['reached_goal'],25,TEAL,'mono','rm')
        dot(d,(617,297),6,AMBER); txt(d,(634,297),'按预期停车',17); txt(d,(905,297),counts['expected_stop'],25,AMBER,'mono','rm')
        d.line((609,333,914,333),fill=LINE)
        active=rows[n-1] if n else None
        txt(d,(609,367),'最近完成的试验',15,MUTED)
        txt(d,(609,398),CASES[active['case']] if active else '等待第一组结果',22,INK,'bold')
        if active: txt(d,(609,440),f"第 {active['repeat']} 次重复  ·  仿真 {float(active['sim_sec']):.1f} 秒",16,MUTED)
        footer(d,'每种场景独立运行三次',f'TRIAL  {n:02d} / {len(rows)}',n/len(rows),
               '按实际执行顺序点亮。绿色代表到达终点，棕色代表在指定条件下安全停车。')
        frames.append(im)
    encode('06A',frames,[450]+[210]*(len(frames)-2)+[1800])


def series(scenario,mode):
    rows=read_csv(VAL/f'{mode}_{scenario}_r1'/'samples.csv')
    # Join adjacent navigation phases; omit the settling interval between lift commands.
    blocks=[PHASES[scenario]] if scenario=='orbit_lift' else [('lift_up',),('lift_down',)]
    series=[]; elapsed=0.
    for phases in blocks:
        valid=[r for r in rows if r['phase'] in phases and r['spot_error_m'] and r['sim']]
        time=np.array([float(r['sim']) for r in valid])
        values=np.array([100*float(r['spot_error_m']) for r in valid])
        times=elapsed+time-time[0]
        series.append((times,values)); elapsed=times[-1]
    return [(times/elapsed,vs) for times,vs in series]


def chart(d,box,collection,fraction,ymax,labels):
    x0,y0,x1,y1=box
    for val in (0,ymax/2,ymax):
        y=y1-(y1-y0)*val/ymax
        d.line((x0,y,x1,y),fill=LINE)
        txt(d,(x0-8,y),f'{val:g}',13,MUTED,'mono','rm')
    for x in (0,.5,1):
        xp=x0+(x1-x0)*x
        d.line((xp,y0,xp,y1), fill=LINE)
        if labels: txt(d,(xp,y1+15),f'{int(x*100)}%',13,MUTED,'mono','mm')
    for blocks,color in collection:
        for ts,vs in blocks:
            mask=ts<=fraction+1e-8
            pts=[(x0+(x1-x0)*t,y1-(y1-y0)*min(ymax,max(0,v))/ymax) for t,v in zip(ts[mask],vs[mask])]
            if len(pts)>1: d.line(pts,fill=color,width=2)
    cursor=x0+(x1-x0)*fraction
    d.line((cursor,y0,cursor,y1),fill='#758b8e',width=1)


def comparison():
    runs=read_csv(HERE.parent/'output/tracking_comparison.csv')
    curves={sc:[(series(sc,'baseline'),AMBER),(series(sc,'optimized'),TEAL)] for sc in PHASES}
    means={(sc,m):np.mean([float(r['rms_cm']) for r in runs if r['scenario']==sc and r['mode']==m])
           for sc in PHASES for m in ('baseline','optimized')}
    frames=[]
    for fraction in np.linspace(0,1,65):
        im,d=sheet('06C','正式实验数据回放')
        card(d,(24,95,607,478)); card(d,(621,95,936,478))
        panel_label(d,42,120,'落点误差随动作变化')
        for color,x,name in [(AMBER,367,'优化前'),(TEAL,465,'优化后')]:
            d.line((x,120,x+17,120),fill=color,width=3); txt(d,(x+23,120),name,14,MUTED)
        txt(d,(47,158),'绕障 + 升降  /  cm',16,INK,'bold')
        chart(d,(81,186,573,272),curves['orbit_lift'],fraction,24,False)
        txt(d,(47,313),'原地升降  /  cm',16,INK,'bold')
        chart(d,(81,340,573,423),curves['static_lift'],fraction,5,True)
        panel_label(d,640,120,'两次重复的平均 RMS')
        for y,sc,name in [(171,'orbit_lift','绕障 + 升降'),(312,'static_lift','原地升降')]:
            txt(d,(643,y),name,18,INK,'bold')
            a,b=means[(sc,'baseline')],means[(sc,'optimized')]
            txt(d,(643,y+41),f'{a:.2f} → {b:.2f}',28,TEAL,'mono')
            txt(d,(645,y+77),f'厘米   ·   降低 {(1-b/a)*100:.1f}%',16,MUTED)
        d.line((644,280,913,280),fill=LINE)
        footer(d,'落点到指定照明点的距离',f'MOTION  {fraction*100:3.0f}%',fraction,
               '曲线取各模式第 1 次试验，按各自有效动作时长对齐。右侧为两次重复的均方根误差。')
        frames.append(im)
    encode('06C',frames,[400]+[95]*63+[1700])


def rehearsal():
    summary=json.loads((REHEARSAL/'summary.json').read_text())
    chapters=[('static_lift','原地升降',7),('orbit_lift','绕障与升降',8),('safety','感知中断停车',9)]
    frames=[]; durations=[]
    for ci,(key,name,page) in enumerate(chapters):
        trial=next(t for t in summary['trials'] if t['scenario']==key)
        rows=read_csv(REHEARSAL/key/'samples.csv')
        safety_events=[]
        if key=='safety':
            onset=min(float(r['sim']) for r in rows if r['phase']=='source_loss')
            rows=[r for r in rows if r['phase'] in ('safety_moving','source_loss','source_recovery','emergency_stop') and float(r['sim'])>=onset-1.5]
            log=[json.loads(line) for line in (REHEARSAL/key/'events.jsonl').read_text().splitlines()]
            safety_events=[(e['sim'],e['state']) for e in log if e['type']=='nav' and e.get('sim') is not None]
        elif key=='static_lift':
            rows=[r for r in rows if r['phase'] in ('lift_up','lift_up_settled_settling','lift_up_settled','lift_down','lift_down_settled')]
        else:
            rows=[r for r in rows if r['phase'] in ('navigation','injected','hold')]
        ts=np.array([float(r['sim']) for r in rows]); ts=ts-ts[0]
        trace=[(float(r['x']),float(r['y']),0.) for r in rows] if ci==1 else None
        if trace:
            # Heading of the plotted trail; the marker represents direction of travel.
            for k in range(1,len(trace)):
                x,y,_=trace[k]; a,b,old=trace[k-1]
                yaw=np.arctan2(y-b,x-a) if np.hypot(y-b,x-a)>.0001 else old
                trace[k]=(x,y,yaw)
        page_image=Image.open(HERE.parent/f'artifacts/final_pages/page-{page:02d}.png').convert('RGB')
        for j,fraction in enumerate(np.linspace(0,1,31)):
            index=min(len(rows)-1,int(np.searchsorted(ts,ts[-1]*fraction)))
            r=rows[index]
            im,d=sheet('06D','最终复演记录与报告')
            card(d,(24,95,655,478)); card(d,(670,95,936,478))
            panel_label(d,43,119,f'演示 {ci+1} / 3   ·   {name}')
            panel_label(d,688,119,f'最终报告  ·  第 {page} 页')
            fit_picture(im,page_image,(688,143,919,457),'#e5ebe8')
            if ci==1:
                plan(d,(46,145,633,365),trace,index,(3.,-1.4),(1.,-1.4,.30,.30))
                txt(d,(49,388),'俯视实测轨迹  ·  三角形为行进方向',15,MUTED)
            else:
                key_y='lift_joint' if ci==0 else 'linear_mps'
                vs=np.array([abs(float(rr[key_y] or 0)) for rr in rows])
                if ci==0: vs=vs*100.
                txt(d,(49,159),'灯杆伸长量 / cm' if ci==0 else '底盘线速度指令的绝对值 / m/s',16,INK,'bold')
                chart(d,(92,204,606,341),[([(ts/ts[-1],vs)],TEAL)],fraction,35 if ci==0 else .18,False)
                for q in (0,.5,1):
                    txt(d,(92+514*q,361),f'{ts[-1]*q:.1f}s',13,MUTED,'mono','mm')
                if ci==2:
                    nav_state=next((state for when,state in reversed(safety_events) if when<=float(r['sim'])),None)
                    state={'safety_moving':'正在绕行','source_loss':'视觉数据中断','source_recovery':'视觉恢复后保持停车',
                           'emergency_stop':'急停生效' if nav_state=='emergency_stop' else '解除急停后保持停车'}[r['phase']]
                    txt(d,(49,392),state,17,AMBER if r['phase']!='safety_moving' else TEAL,'bold')
            if ci<2:
                spot='—' if not r['spot_error_m'] else f"{float(r['spot_error_m'])*100:.2f} cm"
                txt(d,(49,438),'当前落点误差',16,MUTED); txt(d,(176,438),spot,23,TEAL,'mono')
            else:
                txt(d,(49,438),'中断到停车  ·  墙钟时间',16,MUTED)
                txt(d,(267,438),f"{trial['source_loss_stop_wall_sec']:.3f} s",23,TEAL,'mono')
            txt(d,(632,438),f"{trial['checks_passed']}/{trial['checks_total']} 项通过",17,TEAL,'bold','rm')
            note='三次复演共通过 123 项检查。右图为已归档的 LaTeX 报告页面。'
            footer(d,name,f'CHAPTER {ci+1}/3   +{ts[index]:05.1f}s',(ci+fraction)/3,note)
            frames.append(im); durations.append(750 if j==30 else 115)
    im,d=sheet('06D','最终复演记录与报告')
    card(d,(24,95,936,478))
    panel_label(d,44,123,'三章复演结果')
    txt(d,(45,185),f"{summary['checks_passed']} / {summary['checks_total']}",45,TEAL,'mono')
    txt(d,(329,190),'项检查通过',23,INK,'bold')
    for i,(key,name,_) in enumerate(chapters):
        tr=next(t for t in summary['trials'] if t['scenario']==key)
        y=260+72*i
        dot(d,(54,y),6,TEAL)
        txt(d,(73,y),name,21,INK,'bold')
        txt(d,(381,y),f"{tr['checks_passed']} / {tr['checks_total']}",24,TEAL,'mono','rm')
    cover=Image.open(HERE.parent/'artifacts/final_pages/page-01.png').convert('RGB')
    fit_picture(im,cover,(551,113,906,457),'#e8eeeb')
    footer(d,'最终演示与 LaTeX 报告',f"CHECKS  {summary['checks_passed']}/{summary['checks_total']}",1,
           '演示数据、三章复演记录和十页项目报告均已归档。')
    frames.append(im); durations.append(1900)
    encode('06D',frames,durations)


if __name__=='__main__':
    import sys
    for stage in sys.argv[1:] or ('06A','06C','06D'):
        {'06A':matrix,'06C':comparison,'06D':rehearsal}[stage]()
