from pathlib import Path
import csv,collections,statistics,math
folder=Path(__file__).resolve().parent
rows=list(csv.DictReader((folder/'arc_all.csv').open(encoding="utf-8-sig")))
samples=[x for x in rows if x['row_type']=='sample']
arc=[x for x in samples if x['base_mode']=='arc']
locked=[x for x in arc if x['arc_radius_m']]
motion=[x for x in arc if x['arc_direction']]
translate=[x for x in motion if x['arc_aligning']=='0']
turn=[x for x in motion if x['arc_aligning']=='1']

import zipfile,html,json
def wcsv(name,fields,rr):
 with (folder/name).open("w",encoding="utf-8-sig",newline="") as fp:
  w=csv.DictWriter(fp,fieldnames=fields.split(),extrasaction="ignore");w.writeheader();w.writerows(rr)
def firstval(field):
 return next((float(r[field]) for r in samples if r[field]),None)
start=firstval("base_wake_sent_s")
reset=firstval("base_last_reset_s")
back=firstval("base_recovered_s")
print('wake reset and reconnect',round(reset-start,3) if reset and start else None,round(back-reset,3) if back and reset else None)
keyfields="trial_s utc event reason base_link_state base_reset_marker arc_reason arc_last_stop arc_radius_m arc_direction arc_aligning arc_using_last arc_position_left_ms arc_sweep_deg heading_deg wheel_cmd_left_mm_s wheel_cmd_right_mm_s encoder_left encoder_right last_zero_reason"
changes='base_link_state base_mode arc_radius_m arc_direction arc_aligning arc_using_last arc_reason arc_last_stop zero_pending'.split()
events=[r for i,r in enumerate(rows) if not i or r['event'] or any(r[k]!=rows[i-1][k] for k in changes)]
wcsv('timeline.csv',keyfields,events)
byframe={}
for r in arc:
 if r['frame_seq']:
  byframe.setdefault(r['frame_seq'],r)
frames=list(byframe.values())
wcsv('detections.csv','trial_s frame_seq capture_s image_w_px image_h_px detector_size detector_height arc_crop arc_box_check raw_box_height_px best_person_score selected_score people person_percent frame_age_ms inference_ms box_left_px box_top_px box_right_px box_bottom_px camera_pan_cmd_deg camera_tilt_cmd_deg tracking_error_x_px tracking_error_y_px arc_direction arc_aligning arc_using_last arc_position_left_ms arc_reason arc_last_stop',frames)
wcsv('motion.csv','trial_s utc base_mode heading_deg odom_x_mm odom_y_mm center_travel_mm encoder_left encoder_right wheel_cmd_left_mm_s wheel_cmd_right_mm_s wheel_sent_left_mm_s wheel_sent_right_mm_s wheel_encoder_left_mm_s wheel_encoder_right_mm_s arc_radius_m arc_estimated_m arc_direction arc_aligning arc_sweep_deg arc_align_deg arc_pan_gap_deg arc_using_last arc_position_left_ms arc_last_stop camera_pan_cmd_deg camera_tilt_cmd_deg frame_seq people selected_score arc_box_check near_bits bump_drop_bits arc_guard guard zero_pending stop_unconfirmed', [r for r in samples if float(r['trial_s'])>=float(arc[0]['trial_s'])-.5])
def encdist(a,b):
 l,r=[((int(b["encoder_"+k])-int(a["encoder_"+k])+32768)%65536-32768)*math.pi*72/508.8 for k in ['left','right']]
 return [round(q,3) for q in (l,r,(l+r)/2,math.degrees((r-l)/235))]
last=samples[-1]
zero=last['last_zero_ack_s']
print("rows / samples / frames / holding",len(rows),len(samples),len(frames),len([r for r in arc if r['arc_using_last']=='1']))
print("enc give l r signed travel yaw",encdist(arc[0],last))
if translate:print('translate to last',encdist(translate[0],last))
print("guard and misses",collections.Counter((r["arc_box_check"],r['arc_using_last']) for r in motion),[r["arc_position_left_ms"] for r in motion if r['arc_using_last']=='1'])
print("final",[(k,last[k]) for k in ("heading_deg","odom_x_mm","odom_y_mm","center_travel_mm","control_held","wheel_cmd_left_mm_s","wheel_cmd_right_mm_s","last_zero_write_s","last_zero_ack_s","last_zero_reason")])
print("events",[(e["trial_s"],e["event"],e["reason"],e["arc_last_stop"]) for e in events if e["event"] or e["arc_last_stop"]][-8:])

import itertools
assert sum(bool(r["event"]=="marker") for r in rows)==7
runs=[list(v) for k,v in itertools.groupby(samples,key=lambda x:x["base_mode"]=="arc") if k]
assert len(runs)==3 and len(translate)>0
assert all(r['base_online']=='1' and r['bump_drop_bits']=='0' and r['near_bits']=='0' and not r['arc_guard'] for r in arc)
assert all(int(r["missed_samples"] or 0)==0 and int(r["dropped_events"] or 0)==0 for r in rows)
assert all(r["control_held"]=='0' and r["wheel_cmd_left_mm_s"]==r["wheel_cmd_right_mm_s"]==r["wheel_sent_left_mm_s"]==r["wheel_sent_right_mm_s"]=="0" and r["encoder_left"]=="502" and r["encoder_right"]=="65510" for r in samples[-100:])
assert all(r['lift_direction']=='0' and r['lamp_pan_enabled']=='0' and r['lamp_tilt_enabled']=='0' for r in samples)
both=[r for r in translate if int(r["wheel_sent_left_mm_s"])>0 and int(r["wheel_sent_right_mm_s"])>0]
d=encdist(both[0],last)[2]
def view(r,k):return float(r[k] or 0)
def phase(r):
 return "turn" if r["arc_aligning"]=="1" else "forward" if r["arc_direction"] else "stationary_request"
summary=[]
parts=[]
for i,run in enumerate(runs,1):
 for r in run:r["part"]=i;r["phase"]=phase(r)
 sub={r["frame_seq"]:r for r in run if r['frame_seq']}
 moving=[r for r in run if r["arc_direction"]]
 end=next(r for r in samples if view(r,"trial_s")>=view(run[-1],"trial_s")+.65)
 rot=encdist(run[0],end)[-1]
 reason=next((r["arc_last_stop"] for r in run if r["arc_last_stop"]),"试验程序主动发出停车，最近采样画面年龄 803 ms")
 wmax=max(abs(int(r["wheel_sent_"+s+"_mm_s"])) for r in run for s in ("left","right"))
 summary.append(dict(part=i,requested_max_mm_s=[25,50,50][i-1],max_abs_sent_mm_s=wmax,
  start_s=run[0]["trial_s"],end_s=run[-1]["trial_s"],frames=len(sub),selected=sum(bool(r['selected_score']) for r in sub.values()),
  heading_change_deg=rot,arc_degrees_after_fwd=round(view(run[-1],"arc_sweep_deg")-view(both[0],"arc_sweep_deg"),2) if i==3 else 0,
  fwd_encoder_mm=d if i==3 else 0,stop=reason,zero_ack_ms=round((float(end["last_zero_ack_s"])-float(end["last_zero_request_s"]))*1000,1)))
 parts.extend(run)
wcsv("parts.csv","part requested_max_mm_s max_abs_sent_mm_s start_s end_s frames selected heading_change_deg arc_degrees_after_fwd fwd_encoder_mm stop zero_ack_ms",summary)
wcsv("motion.csv","part phase trial_s utc base_mode heading_deg odom_x_mm odom_y_mm center_travel_mm encoder_left encoder_right wheel_cmd_left_mm_s wheel_cmd_right_mm_s wheel_sent_left_mm_s wheel_sent_right_mm_s wheel_encoder_left_mm_s wheel_encoder_right_mm_s arc_radius_m arc_estimated_m arc_direction arc_aligning arc_sweep_deg arc_align_deg arc_pan_gap_deg arc_using_last arc_position_left_ms arc_last_stop camera_pan_cmd_deg camera_tilt_cmd_deg frame_seq people selected_score arc_box_check near_bits bump_drop_bits arc_guard guard zero_pending stop_unconfirmed",parts)
print(summary)
print("samples",len(samples),"frames",len(frames),"fwd",d)

def step_graph(points):
    out=['<svg viewBox="0 0 740 230" role="img" aria-label="第三段轮速指令。转向时两轮符号相反，随后两轮同时向前。">']
    x=lambda v:52+(v-379.0)*316
    y=lambda v:145-2.0*v
    for q in (-20,0,20,40,50):
        out.append(f'<line x1="52" x2="715" y1="{y(q)}" y2="{y(q)}" stroke="#bfd1cd"/><text x="43" y="{y(q)+4}" text-anchor="end">{q}</text>')
    for q in (379,379.5,380,380.5,381):
        out.append(f'<text x="{x(q)}" y="213" text-anchor="middle">{q-379:.1f} s</text>')
    for k,color in [('left','#27659c'),('right','#06735b')]:
        col='wheel_sent_'+k+'_mm_s'
        pts=" ".join(f'{x(view(r,"trial_s")):.2f},{y(view(r,col)):.1f}' for r in points)
        out.append(f'<polyline fill="none" stroke="{color}" stroke-width="2.5" points="{pts}"/>')
        for r in points:
            out.append(f'<circle cx="{x(view(r,"trial_s")):.2f}" cy="{y(view(r,col)):.1f}" r="3.4" fill="{color}"><title>{r["trial_s"]} s · {k} {r[col]} mm/s</title></circle>')
    for v,caption in [(379.6966,"双轮向前"),(380.6234,"请求停车")]:
        out.append(f'<path d="M{x(v)} 30 V192" stroke="#a94418" stroke-dasharray="5 4"/><text x="{x(v)}" y="22" text-anchor="middle">{caption}</text>')
    return ''.join(out)+'</svg>'
chart=step_graph([r for r in runs[-1] if 379<=view(r,'trial_s')<=381.05])
tab=''.join(f'<tr><td>{r["part"]}</td><td>{r["requested_max_mm_s"]}</td><td>{r["selected"]} / {r["frames"]}</td><td>{abs(r["heading_change_deg"]):.1f}°</td><td>{r["fwd_encoder_mm"]/10:.1f} cm</td></tr>' for r in summary)
html=f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>坐姿手控圆弧 · 2.20 米短弧</title>
<style>html{{background:#eef4f2;color:#163735;font:16px/1.65 system-ui,"Microsoft YaHei",sans-serif}}body{{max-width:840px;margin:20px auto;padding:0 13px}}header,section{{background:white;padding:clamp(16px,3vw,28px);margin:14px 0;border:1px solid #d4e0dc;border-radius:14px}}h1,h2,p{{margin:0 0 11px}}p:last-child{{margin:0}}h1{{font-size:clamp(1.45rem,3vw,2rem)}}h2{{font-size:1.16rem}}small,footer{{color:#475e5c}}.note{{color:#943e18}}.blue{{color:#27659c}}.green{{color:#06735b}}svg{{display:block;width:100%;margin:8px 0}}text{{font-size:13px;fill:#445d60}}table{{border-collapse:collapse;width:100%;font-size:.92em;margin:12px 0}}th,td{{text-align:left;vertical-align:top;padding:7px;border-bottom:1px solid #d7e4dc}}th{{font-weight:600;background:#eef5f1}}td:first-child{{white-space:nowrap}}code{{font-size:.88em;overflow-wrap:anywhere}}@media print{{section,header{{break-inside:avoid}}body{{margin:0}}}} </style>
<header><small>移动照明机器人　/　2026-12-18　/　手控圆弧实测</small><h1>坐姿目标，2.20 米短弧</h1>
<p><b class="green">第三段进入圆弧，沿弧前进约 8.5 cm，绕人约 2.2°。</b> 前两段停在调整方向阶段。三次分别锁定圆心，车头共右转约 57.4°，其中大部分属于原地转向。</p>
<p>双轮停止后编码器保持不变。控制已释放。灯光云台和推杆均未启动。</p></header>
<section><h2>三段记录</h2><table><tr><th>段</th><th>轮速上限<br>mm/s</th><th>选中人体<br>独立帧</th><th>车头右转</th><th>沿弧前进</th></tr>{tab}</table>
<p>三段圆弧模式共 308 个定时采样点。未记录到近障或碰撞触发。转向时软件另行限速，前两段记录到的最大单轮指令分别为 21 和 23 mm/s。第三段前进时指令最高 50 mm/s。</p>
<p><b class="blue">左轮</b>　<b class="green">右轮</b>　发送指令，单位 mm/s。横轴从试验第 379 秒起计。</p>{chart}
<small>取首次记录到两轮同向前进至停稳的左右编码器增量 201 和 183，按项目换算系数 π × 72 / 508.8 mm 每计数取平均，得到 85.36 mm。同期扫角从 0.1° 增至 2.3°。实测采样间隔约 0.1 秒，里程受轮滑和编码器标定影响。输入半径是现场估值，该短弧不足以验证真实半径精度。</small></section>
<section><h2>为什么三段会停</h2>
<p><b>第一段 · 驾驶台旧画面到期。</b> 18 帧都识别到人。4642 号帧拍下后约 850.1 ms，轮速授权过期并触发停车。按识别耗时反推，4646 号帧约提前 90 ms 算好，但未赶上底盘更新。记录不足以定位在读取、线程调度还是串口更新上耽搁。</p>
<p><b>第二段 · 有效定位超过半秒。</b> 6750 号帧置信度 77.0%，6754 号帧最高只有 8.3%，低于 30% 门槛。程序短暂沿用定位，剩余时间采样为 264、176 和 71 ms。6757 号帧已重新检出人，但没有及时续上这次行驶。半秒从最近一次有效定位起算，首次漏检时已经过了一部分。</p>
<p><b>第三段 · 试车程序发出停车。</b> 380.600 s 时，8004 号帧仍识别到人，画面已拍下 803 ms。380.623 s 时收到试车程序的停车指令。最符合试车端单独设置的 800 ms 限制。试车日志将多个停止条件合在一起，无法进一步排除瞬时状态变化。这一段没有驾驶台圆弧故障停车事件。</p>
<p class="note">画面年龄从曝光开始计时，包含拍摄后等待、识别和传递。驾驶台 850 ms 和试车端 800 ms 是并行的画面时限。500 ms 定位保持从接收新有效定位起算。三个时间不能相加。</p></section>
<section><h2>速度与记录边界</h2>
<p>50 mm/s 是给车轮的指令上限。车身回报的短时轮速估算高于该值，右轮最高约 96 mm/s。两轮开始同向后约 0.93 秒发出停车指令，随后仍有编码器变化。未做外部测速，继续提速前应先核准编码器换算和停车距离。</p>
<p>唤醒后 {reset-start:.2f} 秒出现软复位，{back-reset:.2f} 秒后恢复回包。三次行驶都在恢复后进行。最后一次从请求零速到收到零速确认约 78 ms，确认后仍核对了编码器是否稳定。</p>
<small>记录编号 20261218T225640Z-aa752a8d　·　7 个标记　·　{len(samples)} 个采样点　·　{len(rows)-len(samples)} 个事件　·　漏采和丢弃事件均为 0。原始导出见 arc_all.csv，分段汇总见 parts.csv，轮速与姿态见 motion.csv，识别去重见 detections.csv，时序见 timeline.csv。</small></section></html>"""
assert len(arc)==308
(folder/'report.html').write_text(html,encoding='utf8')
files=['report.html','arc_all.csv','parts.csv','motion.csv','detections.csv','timeline.csv']
with zipfile.ZipFile(folder/'arc_220_hold.zip','w',compression=zipfile.ZIP_DEFLATED) as z:
 for k in files:z.write(folder/k,arcname=k)
with zipfile.ZipFile(folder/'arc_220_hold.zip') as z:assert z.testzip() is None and len(z.namelist())==len(files)
print('verified',len(arc),len(samples),len(rows),max(view(r,'wheel_encoder_right_mm_s') for r in both))
