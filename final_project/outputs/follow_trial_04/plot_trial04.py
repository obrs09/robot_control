"""Regenerate the trial-4 figures from archived console logs with Python, ReportLab and Windows fonts."""
from reportlab.pdfgen import canvas
from reportlab.pdfbase import pdfmetrics as fm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor
import hashlib, os
from pathlib import Path
here=Path(__file__).resolve().parent
os.chdir(here.parents[1])
from pathlib import Path
import csv, statistics as st, collections as co, math, itertools
root=Path('outputs/follow_evidence_20261206')
def read(p):
 with (root/p).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
a=read('primary/04_active_10Hz.csv')
u=read('primary/04_unique_frames.csv')
w=read('windows/attempt_04_id_7.csv')
z=[r for r in w if r['event']=='follow_stop'][0]
def num(r,k):return float(r[k])
def col(rs,k):return [num(r,k) for r in rs]
start=num(a[0],'elapsed_s')
def t(r):return num(r,'elapsed_s')-start
def nz(r):return any(num(r,'wheel_cmd_'+side+'_mm_s')!=0 for side in ('left','right'))
b=[r for r in w if r['row_type']=='sample' and t(r)>=0]
m=[r for r in a if nz(r)]
post=[r for r in b if t(r)>=t(z)]

pdfdir=Path("output/pdf")
pdfdir.mkdir(parents=True,exist_ok=True)
for line in (root/'SHA256SUMS.txt').read_text(encoding='utf-8').splitlines():
    digest,fn=line.split('  ',1)
    if fn.startswith(('primary/','windows/attempt_04')):
        assert hashlib.sha256((root/fn).read_bytes()).hexdigest()==digest
assert a==[r for r in w if r['follow_running_id']=='7']
assert len(a)==147 and len(u)==len(set(r['capture_s'] for r in a))==71
assert all(r['base_online']=='1' and r['odom_epoch']=='12' and r['sync_mode']=='off'
           and r['missed_samples']==r['dropped_events']=='0' for r in b)
assert all(r['follow_goal_m']=='1.5' for r in a)
assert len(m)==118 and all(nz(r) for r in a[-118:])
stop=t(z); begin=t(m[0]); goal=num(a[0],'follow_goal_m')
peak=max(a,key=lambda r:num(r,'follow_estimated_m'))
aligned=next(r for r in m if abs(num(r,'follow_bearing_deg'))<2)
last=a[-1]
returned=next(r for r in post if r['people']=='1')
lost=len({r['capture_s'] for r in post if t(r)<t(returned) and r['people']=='0'})
assert lost==5 and not any(nz(r) for r in post[1:])
assert not any(r['follow_running_id'] for r in post)
def vel(r):return (num(r,'wheel_cmd_left_mm_s')+num(r,'wheel_cmd_right_mm_s'))/2
def travel(r):return (num(r,'travel_mm')-num(a[0],'travel_mm'))/1000
# Zero-order hold between the current and following logged request.
integral=[0.]
for r,r2 in zip(b,b[1:]):
    integral.append(integral[-1]+vel(r)*(t(r2)-t(r))/1000)
ack=num(post[1],'last_zero_ack_s')-num(z,'monotonic_s')
active_end=len(a)-1
print('t0 / forward / nonzero / aligned / stop / ack delay / reacquisition',
      start,t(next(r for r in a if r['follow_motion']=='向前跟随')),begin,t(aligned),stop,ack,t(returned))
print('active period / full window, encoder and requested travel (m)',
      travel(last),integral[active_end],travel(b[-1]),integral[-1])
print('peak / end range, max |bearing| after alignment', t(peak),peak['follow_estimated_m'],
      last['follow_estimated_m'],max(abs(num(r,'follow_bearing_deg')) for r in a if t(r)>=t(aligned)))
print('nonzero commands',len(m),'unique frames',len(u),'lost',lost)
with (here/'trial04_series.csv').open('w',encoding='utf-8-sig',newline='') as f:
    fields=['elapsed_s','sample_no','follow_running_id','follow_goal_m','follow_estimated_m','follow_bearing_deg',
            'wheel_cmd_left_mm_s','wheel_cmd_right_mm_s','travel_mm','frame_seq','people','capture_s','detection_score']
    writer=csv.writer(f)
    writer.writerow(['relative_s','encoder_travel_m','request_integral_m']+fields)
    for r,v in zip(b,integral):
        writer.writerow([round(t(r),6),travel(r),round(v,6)]+[r[k] for k in fields])
for font,file in [('Reg','arial.ttf'),('Bold','arialbd.ttf'),('CN','msyh.ttc'),('CNB','msyhbd.ttc')]:
    fm.registerFont(TTFont(font,'C:/Windows/Fonts/'+file,subfontIndex=0))
ink='#172E40'; muted='#4E6172'; grid='#DBE4E9'; teal='#007769'; blue='#265CB0'; amber='#B96109'
red='#A63532'; steel='#627586'; violet='#65479F'
W,H=860,814
left,right=65,835
def X(v):return left+(right-left)*v/16.65
def figure(en):
    name='trial04_'+('en' if en else 'zh')
    c=canvas.Canvas(str(pdfdir/(name+'.pdf')),pagesize=(W,H),pageCompression=1,invariant=1)
    def L(zh,eng):return eng if en else zh
    c.setTitle(L('定距跟随实验 · 第 4 次','Distance following | Trial 4'))
    c.setAuthor('Mobile Lighting Robot')
    def line(x,y,x2,y2,color=grid,width=.8,dash=()):
        c.setLineWidth(width); c.setDash(list(dash)); c.setStrokeColor(HexColor(color));c.line(x,H-y,x2,H-y2)
    def fill(x,y,w,h,color):
        c.setFillColor(HexColor(color)); c.rect(x,H-y-h,w,h,fill=1,stroke=0)
    def text(x,y,txt,sz=14,color=ink,bold=False,align='left'):
        font=('Bold' if bold else 'Reg') if en or txt.isascii() else ('CNB' if bold else 'CN')
        c.setFont(font,sz); c.setFillColor(HexColor(color))
        wid=fm.stringWidth(txt,font,sz)
        px=x-({'left':0,'center':.5,'right':1}[align])*wid
        assert px>=0 and px+wid<=W,(txt,px,wid)
        c.drawString(px,H-y,txt)
        return wid
    def dot(x,y,color,r=3.5):
        c.setFillColor(HexColor(color));c.setStrokeColor(HexColor('#FFFFFF'));c.setLineWidth(.9);c.setDash([])
        c.circle(x,H-y,r,stroke=1,fill=1)
    def plot(points,color,width=2.25,dash=(),step=False):
        c.saveState();c.setLineJoin(1);c.setLineCap(1 if not dash else 0)
        c.setStrokeColor(HexColor(color));c.setLineWidth(width);c.setDash(list(dash))
        path=c.beginPath();x,y=points[0];path.moveTo(x,H-y)
        for x,yn in points[1:]:
            if step:path.lineTo(x,H-y)
            y=yn;path.lineTo(x,H-y)
        c.drawPath(path);c.restoreState()
    def legend(y,items):
        end=right
        for label,color,ds in reversed(items):
            wid=text(end,y,label,13.5,muted,align='right')
            line(end-wid-36,y-4,end-wid-7,y-4,color,2.2,ds)
            end-=wid+54
        return end
    def panel(label,title,yt,h,lo,hi,ticks,fmt,keys=()):
        def Y(v):return yt+h-(v-lo)/(hi-lo)*h
        text(19,yt-12,label,16,teal,True)
        tw=text(left,yt-12,title,16.2,ink,True)
        assert left+tw<legend(yt-12,keys)+10,title
        fill(X(0),yt,X(begin)-X(0),h,'#F2F5F7')
        fill(X(stop),yt,right-X(stop),h,'#FBEFEC')
        for xt in range(0,17,2):line(X(xt),yt,X(xt),yt+h,'#E3EAEE',.7)
        for v in ticks:
            line(left,Y(v),right,Y(v),grid,.8)
            text(left-10,Y(v)+4.4,fmt(v),13.2,muted,align='right')
        for tt,color in [(begin,steel),(stop,red)]:line(X(tt),yt,X(tt),yt+h,color,1.1,(4,3))
        return Y
    text(19,31,L('定距跟随实验  /  第 4 次','Distance following  /  Trial 4'),22.5,ink,True)
    text(right,29,L('运行 14.67 秒     ·     147 条采样     ·     71 帧独立曝光','14.67 s active     /     147 samples     /     71 distinct frames'),13.6,muted,align='right')
    line(19,44,right,44,'#B2C5CC',1)
    text(X(begin),65,L('2.90 s   首次非零轮速请求','2.90 s   First nonzero request'),13.8,steel,True,'center')
    text(X(stop),65,L('14.67 s   丢框停车','14.67 s   Stop on target loss'),13.8,red,True,'center')
    y=panel('A',L('估计人车间距（m）','Estimated separation (m)'),101,142,1.4,2.48,[1.5,1.8,2.1,2.4],lambda v:f'{v:.1f}',
      [(L('控制器估距','Estimate'),teal,()),(L('启动阈值 1.68 m','Start threshold 1.68 m'),amber,(2,3)),(L('目标 1.50 m','Setpoint 1.50 m'),steel,(7,4))])
    for v,color,ds in [(1.68,amber,(2,3)),(1.5,steel,(7,4))]:line(left,y(v),X(stop),y(v),color,1.55,ds)
    def curve(rs,k,Y,color,width=2.3,ds=(),step=False):
        plot([(X(t(r)),Y(num(r,k))) for r in rs],color,width,ds,step)
    curve(a,'follow_estimated_m',y,teal)
    for r in (peak,last):dot(X(t(r)),y(num(r,'follow_estimated_m')),teal)
    text(X(t(peak))-9,y(2.33)-3,L('峰值 2.33','Peak 2.33'),14.2,teal,True,'right')
    text(X(t(last))-6,y(2.03)+18,'2.03',14,teal,True,'right')
    text((X(stop)+right)/2,y(2.03)-8,L('连续 5 帧','No box in'),12.6,red,True,'center')
    text((X(stop)+right)/2,y(2.03)+10,L('无人体框','5 frames'),12.6,red,False,'center')
    y=panel('B',L('目标相对车头的估计方位角（°）','Estimated bearing relative to chassis (°)'),286,108,-2.6,20,[0,5,10,15],lambda v:str(v))
    line(left,y(0),X(stop),y(0),steel,1,(3,3))
    curve(a,'follow_bearing_deg',y,violet,2.15)
    for r in (m[0],aligned):dot(X(t(r)),y(num(r,'follow_bearing_deg')),violet)
    text(X(begin)+15,y(16.4)+4,'16.4°',14,violet,True)
    text(X(t(aligned))+9,y(1.9)-14,L('4.50 s 时降至 1.9°','1.9° at 4.50 s'),13.4,violet,True)
    y=panel('C',L('车身回报的轮速请求（mm/s）','Reported wheel-speed requests (mm/s)'),438,109,-7,93,[0,25,50,75],lambda v:str(v),
      [(L('左轮','Left wheel'),blue,()),(L('右轮','Right wheel'),amber,(6,3))])
    curve(b,'wheel_cmd_left_mm_s',y,blue,2.35,step=True)
    curve(b,'wheel_cmd_right_mm_s',y,amber,2.2,(6,3),True)
    text(X(3.0)+3,y(28)+18,'28',13.4,blue,True)
    text(X(3.0)+3,y(78)+17,'78',13.4,amber,True)
    dot(X(t(post[1])),y(0),red)
    text(X(t(post[1]))-9,y(0)-10,L('14.80 s 双轮请求归零','Both zero at 14.80 s'),13.1,red,True,'right')
    y=panel('D',L('累计路程对照（m）','Cumulative travel (m)'),591,117,-.08,1.55,[0,.4,.8,1.2],lambda v:f'{v:.1f}',
      [(L('编码器估算','Encoder estimate'),teal,()),(L('双轮平均请求速度积分','Integrated mean request'),blue,(6,3))])
    plot([(X(t(r)),y(travel(r))) for r in b],teal)
    plot([(X(t(r)),y(v)) for r,v in zip(b,integral)],blue,2.2,(6,3))
    for v,label,color,dy in [(travel(last),'1.30',teal,-6),(integral[active_end],'0.84',blue,18)]:
        dot(X(t(last)),y(v),color)
        text(X(t(last))-10,y(v)+dy,label,14,color,True,'right')
    for tick in range(0,17,2):text(X(tick),727,str(tick),13.5,muted,align='center')
    text((left+right)/2,749,L('距首条跟随采样的时间（s）','Time from first active sample (s)'),14.4,ink,True,'center')
    line(19,761,right,761,'#B2C5CC',.8)
    text(19,781,L('灰色为首次非零轮速请求前，浅红色为停车事件后。轮速请求归零仅表示指令状态，D 标出最后一条运行采样的读数。','Gray precedes motion requests. Pink follows the stop event. Zero requests do not establish physical standstill.'),12.8,muted)
    text(19,801,L('间距和方位来自控制器估计。实验未独立测量实际人车间距，无法据此评定跟随精度。','Range and bearing are controller estimates. No independent separation measurements were available.'),13,ink,True)
    c.showPage();c.save()
for en in (False,True):figure(en)
