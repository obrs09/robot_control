from pathlib import Path
import csv,math,statistics,collections
folder=Path(__file__).resolve().parent
rows=list(csv.DictReader((folder/'long_arc.csv').open(encoding="utf-8-sig")))
samples=[x for x in rows if x['row_type']=='sample']
marks={int(r['reason']):float(r['trial_s']) for r in rows if r['event']=='marker'}
def n(r,k):return float(r.get(k) or 0)
def t(r):return n(r,'trial_s')
def coord(r):return complex(n(r,'odom_x_mm'),n(r,'odom_y_mm'))
def wheel(a,b,s):
 l='encoder_'+s
 return ((int(b[l])-int(a[l])+32768)%65536-32768)*math.pi*72/508.8
def travel(a,b):return (wheel(a,b,"left")+wheel(a,b,"right"))/2
ir="near_left near_left_front near_left_center near_right_center near_right_front near_right".split()
a=[r for r in samples if marks[97]<=t(r)<=marks[98]]
moving=[r for r in a if r['arc_direction']]
z0,z1=a[0],a[-1]
d=coord(z1)-coord(z0)
unit=d/abs(d)
init=complex(math.cos(math.radians(n(z0,'heading_deg'))),math.sin(math.radians(n(z0,'heading_deg'))))
pts=[(coord(r)-coord(z0))/unit for r in a]
fw=[(coord(r)-coord(z0))/init for r in a]
def summarize(m):
 batch=[r for r in samples if marks[m]<=t(r)<=marks[m+1]]
 run=[r for r in batch if r["arc_direction"]]
 lin=[r for r in run if r["arc_aligning"]=="0"]
 st=batch[0];end=batch[-1]
 assert {r['odom_epoch'] for r in batch}=={'4'}
 assert end['control_held']=='0' and end['wheel_cmd_left_mm_s']==end['wheel_cmd_right_mm_s']=='0' and not n(end,"zero_pending") and not n(end,"stop_unconfirmed")
 first=lin[0] if lin and len(lin)<len(run) else st
 stop=next((r['reason'] for r in rows if r['event']=='arc_stop' and marks[m]<t(r)<marks[m+1]),None)
 if not stop:stop=stoplabels.get(str(m),'')
 stamp=[r for r in batch if r["arc_radius_m"] and r['arc_sweep_deg']]
 item=dict(marker=m,mode=run[0]['arc_direction'] if run else 'pivot',left_mm=round(wheel(st,end,'left'),2),right_mm=round(wheel(st,end,'right'),2),center_mm=round(travel(st,end),2),arc_mm=round(travel(first,end),2) if lin else 0,body_yaw_deg=round(math.degrees((wheel(st,end,"right")-wheel(st,end,"left"))/235),2),sweep_deg=round(n(stamp[-1],"arc_sweep_deg")-n(first,"arc_sweep_deg"),2) if lin else 0,near=sum(bool(n(r,"near_bits")) for r in batch),bump=sum(bool(n(r,"bump_drop_bits")) for r in batch),stop=stop,end_x_mm=end["odom_x_mm"],end_y_mm=end["odom_y_mm"],zero_ack_ms=round(1000*(n(end,'last_zero_ack_s')-n(end,'last_zero_request_s')),2))
 return item,batch

stoplabels={'97':'试验程序因同一帧出现两个人体框而停车','99':'完成手动原地掉头','105':'到达起点附近，按里程停车'}
M=[97,99,101,103,105]
segments=[summarize(k) for k in M]
last=segments[-1][1][-1]
dist=abs(coord(last)-coord(z0))
print("pose estimate gap",dist,"yaw", n(z1,"heading_deg")-n(z0,"heading_deg"))
print("ir", [max(n(r,k) for r in a) for k in ir])
for g,batch in segments:print(g)
def put(name,vals):
 with (folder/name).open('w',encoding="utf-8-sig",newline="") as f:
  w=csv.DictWriter(f,fieldnames=list(vals[0]));w.writeheader();w.writerows(vals)
put("long_segments.csv",[g for g,_ in segments])
timeline=[]
for g,batch in segments:
 for r in batch:
  p=(coord(r)-coord(z0))/unit
  timeline.append(dict(marker=g["marker"],t_s=t(r),mode=g['mode'],along_chord_mm=round(p.real,2),left_of_chord_mm=round(p.imag,2),center_travel_signed_mm=round(travel(batch[0],r),2),
   **{k:r[k] for k in ("arc_direction arc_aligning arc_sweep_deg arc_estimated_m heading_deg wheel_sent_left_mm_s wheel_sent_right_mm_s frame_age_ms people selected_score arc_box_check arc_using_last near_bits bump_drop_bits arc_guard".split()+ir)}))
put('long_trace.csv',timeline)
def path(points,colour,label,stretch=1,css=""):
 p=" ".join(f"{70+1.12*q.real:.1f},{137-stretch*1.12*q.imag:.1f}" for q in points)
 return f'<polyline fill="none" points="{p}" stroke="{colour}" stroke-width="3.2" stroke-linecap="round" stroke-linejoin="round" {css}><title>{label}</title></polyline>'
def traces():
 o=['<svg viewBox="0 0 912 246" role="img" aria-label="长圆弧的编码器里程轨迹，灰线为起终点连线" xmlns="http://www.w3.org/2000/svg">']
 for i in range(8):
  x=70+112*i
  o.append(f'<path d="M{x},50V210" stroke="#e1ebe6"/><text x="{x}" y="232" text-anchor="middle">{i*10}</text>')
 for i in (-1,0,1):
  y=137-i*56
  o.append(f'<path d="M70,{y}H854" stroke="#e1ebe6"/><text x="56" y="{y+5}" text-anchor="end">{5*i}</text>')
 o.append(path([0j,complex(abs(d))],"#84908e","起终点直线",1,'stroke-dasharray="7 6"'))
 for g,batch in segments:
  col={"ccw":"#086b59","pivot":"#c07016","cw":"#315dab"}[g["mode"]]
  zz=[(coord(r)-coord(z0))/unit for r in batch]
  o.append(path(zz,col,"标记 "+str(g['marker'])))
  for q in [zz[0],zz[-1]]:
   o.append(f'<circle cx="{70+1.12*q.real:.1f}" cy="{137-1.12*q.imag:.1f}" r="4.8" fill="{col}" stroke="#fff"/>')
 o.append('<text x="71" y="25">距连线的横向偏移（cm）</text><text x="854" y="25" text-anchor="end">沿起终点连线（cm）</text></svg>')
 return ''.join(o)
def tab(g):
 return '<tr>'+''.join(f'<td>{i}</td>' for i in (g["marker"],{"cw":"顺时针","ccw":"逆时针","pivot":"原地掉头"}[g["mode"]],f'{g["arc_mm"]/10:.2f}',f'{g["sweep_deg"]:+.1f}°',f'{g["body_yaw_deg"]:+.1f}°',g["near"],g["bump"],g["stop"]))+'</tr>'
return_dist=sum(g["arc_mm"] for g,v in segments if g['mode']=='cw')
turn_angle=sum(g["sweep_deg"] for g,v in segments if g['mode']=='cw')
assert len(moving)==118 and {r['arc_direction'] for r in moving}=={'ccw'} and not any(n(r,"near_bits") or n(r,"bump_drop_bits") for g,v in segments for r in v)
assert all(r['base_mode'] in ('arc','manual') for g,v in segments for r in v)
sag=-min(p.imag for p in pts)
doc=f"""<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>2.50 米半径 · 长弧往返</title>
<style>body{{margin:0;background:#f1f5f2;color:#15372f;font:16px/1.7 'Segoe UI','Microsoft YaHei',sans-serif;font-variant-numeric:tabular-nums}}main{{max-width:1060px;padding:24px;margin:auto}}h1,h2,p{{margin:0 0 12px}}h1{{font-size:clamp(24px,4vw,38px);line-height:1.35}}h2{{font-size:20px}}.k{{font-size:13px;letter-spacing:2px;color:#356057}}section{{background:white;border:1px solid #dbe5e0;border-radius:14px;padding:22px;margin:18px 0}}a{{color:#23518e}}.metrics{{display:grid;grid-template-columns:repeat(auto-fit,minmax(175px,1fr));gap:12px}}b{{display:block;font-size:26px;color:#086b59}}.scroll{{overflow-x:auto}}svg{{width:100%;min-width:635px;display:block}}svg text{{fill:#53645f;font-size:14px}}table{{border-collapse:collapse;width:100%;font-size:14px;text-align:right;white-space:nowrap}}td,th{{padding:10px 7px;border-bottom:1px solid #dce6e1}}th{{background:#eff4f3}}td:last-child{{text-align:left}}small{{color:#52645c}}@media(max-width:640px){{main{{padding:10px}}section{{padding:14px}}}}@media print{{.scroll{{overflow:visible}}table{{font-size:10px}}section{{break-inside:avoid}}}}</style>
<main><div class="k">MOVING LIGHT　 /　 2026.12.18　 /　 标记 97–106</div>
<section><h1>2.50 米半径的长弧往返</h1>
<p>目标是沿逆时针圆弧走 1 米，约 22.9°。去程在出现两个人体框时提前停车。现场决定到此为止，原地掉头后按原半径顺时针返回。</p>
<div class="metrics"><div><b>{travel(z0,z1)/10:.1f} cm</b>连续去程弧长</div><div><b>{return_dist/10:.1f} cm</b>分三段返回</div><div><b>+15.6° / {turn_angle:.1f}°</b>累计圆心扫角</div><div><b>{dist/10:.1f} cm</b>返回点与起点的里程差</div></div></section>
<section><h2>弧线有多弯</h2>
<p><strong style="color:#086b59">绿色为去程</strong>　<strong style="color:#315dab">蓝色为回程</strong>　橙色为掉头　灰色虚线连接去程起点和终点。两轴等比例。</p>
<div class="scroll">{traces()}</div>
<p>按编码器重建，去程左轮走了 {wheel(z0,z1,'left')/10:.1f} cm，右轮走了 {wheel(z0,z1,'right')/10:.1f} cm。两轮均值为 {travel(z0,z1)/10:.1f} cm，起点到终点直线距离为 {abs(d)/10:.1f} cm。轨迹离这条直线最远约 {sag/10:.1f} cm，所以这段大半径短弧看起来接近直线。</p>
<small>图将去程起点平移到零，再将起终点连线旋转到水平。轨迹来自车轮里程，扫角来自控制器对锁定圆心的估计。二者共享编码器。回程两次重新锁定，扫角按各段相加。地面打滑、车轮差异和重锁误差未由独立定位校验。返回位置差不能当成实测定位精度。</small></section>
<section><h2>每次为什么停</h2><div class="scroll"><table><thead><tr><th>标记</th><th>动作</th><th>弧长 cm</th><th>扫角</th><th>车身转角</th><th>近障帧</th><th>碰撞/抬轮帧</th><th>结束原因</th></tr></thead><tbody>{''.join(tab(g) for g,v in segments)}</tbody></table></div>
<p>去程 {len(moving)} 条在行采样均为逆时针圆弧。试验程序看到同帧有两个候选框后发出停车请求。当时最高分约 81%。这项单人检查由本次试验额外执行。回程两次因人体观测过期停车，确认目标和车身状态后分段完成。</p>
<p>六路近障原始信号去程峰值从左到右分别为 {'、'.join(str(int(max(n(r,k) for r in a))) for k in ir)}。这是信号读数，不能换算成物距。去回程均未记录到红外近障位、碰撞或抬轮信号。此次没有验证红外能在接近柜门时自动停车，也没有验证自主绕障。</p>
<p><small>车身转角由两轮行程差除以 235 mm 轮距得到。扫角表示车轴围绕估计圆心的位置变化。掉头期间的轮程不计入弧长。轮子按直径 72 mm、每圈 508.8 个计数换算，原始记录约 10 Hz。</small></p></section>
<footer><a href="report.html">三组短弧对照</a>　<a href="long_segments.csv">长弧分段</a>　<a href="long_trace.csv">轨迹及红外</a>　<a href="long_arc.csv">长弧原始记录</a></footer></main></html>"""
(folder/'long_arc.html').write_text(doc,encoding='utf-8')
print('check',return_dist,turn_angle,dist,round(sag,2),len(timeline))
