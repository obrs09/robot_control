from pathlib import Path
import csv,io,statistics as st,collections,json,zipfile,hashlib
folder=Path(__file__).resolve().parent
def read(name):
 with (folder/name).open(encoding="utf-8-sig",newline="") as f:return list(csv.DictReader(f))
def write(name,cols,data):
 with (folder/name).open("w",encoding="utf-8-sig",newline="") as f:
  w=csv.DictWriter(f,fieldnames=cols.split(),extrasaction="ignore")
  w.writeheader();w.writerows(data)
rows=read("arc_all.csv")
samples=[r for r in rows if r["row_type"]=="sample"]
arc=[r for r in samples if r["base_mode"]=="arc"]
assert len(arc)==80 and all(r['base_link_state']=='online' and r['near_bits']==r['bump_drop_bits']=='0' and not r['arc_guard'] for r in arc)
assert {r['arc_radius_m'] for r in arc}=={'','2.2'}
assert all(not float(r['wheel_cmd_'+side+'_mm_s'] or 0) for r in rows for side in ('left','right'))
assert all(not float(r['wheel_sent_'+side+'_mm_s'] or 0) for r in rows for side in ('left','right'))
assert len({(r['encoder_left'],r['encoder_right']) for r in arc})==1
assert all(r['missed_samples']=='0' and r['dropped_events']=='0' for r in samples)
byframe={}
for r in arc:
 if r['frame_seq']:byframe.setdefault(r['frame_seq'],r)
frames=list(byframe.values())
assert len(frames)==17 and sum(bool(r['selected_score']) for r in frames)==13
assert all(r['detector_size']=='416' and r['detector_height']=='256' for r in frames)
write("trial_frames.csv","trial_s utc frame_seq capture_s detector_size detector_height arc_crop arc_box_check raw_box_height_px best_person_score selected_score person_percent detector_percent frame_age_ms inference_ms people box_left_px box_top_px box_right_px box_bottom_px camera_pan_cmd_deg camera_tilt_cmd_deg arc_radius_m arc_reason arc_direction arc_sweep_deg wheel_cmd_left_mm_s wheel_cmd_right_mm_s encoder_left encoder_right near_bits",frames)
def first(key):
 return next(float(r[key]) for r in samples if r[key])
delay=first("base_last_reset_s")-first("base_wake_sent_s")
recovery=first("base_recovered_s")-first("base_last_reset_s")
print("time",delay,recovery)
paired=read("paired_views.csv")
assert len(paired)==31 and sum(int(r["full_count"])>0 for r in paired)==9 and all(int(r["crop_count"])==1 for r in paired)
def metrics(name,label):
 d=read(name)
 gaps=[(float(b['finish_s'])-float(a['capture_s']))*1000 for a,b in zip(d,d[1:])]
 return dict(segment=label,frames=len(d),selected=sum(float(r['selected_score'] or 0)>0 for r in d),
             median_inference_ms=round(st.median(float(r['inference_ms']) for r in d),2),
             max_prev_capture_to_next_finish_ms=round(max(gaps),2),over850=sum(x>850 for x in gaps),gaps=len(gaps),
             verified=sum(r.get('check')=='verified' for r in d),
             unconfirmed=sum(r.get('check')=='unconfirmed' for r in d))
traces=[metrics(name,label) for name,label in (('candidate_acquire.csv','initial'),('final_candidate.csv','center_retest'),('deployed_static.csv','full_verification_loop'),('final_static.csv','deployed_loop'))]
print(traces)
def plot(series):
 w,h=740,192
 n=len(series[0][1])
 def x(i):return 41+(w-60)*i/(n-1)
 def y(v):return 152-v*136
 out=['<svg viewBox="0 0 740 192" role="img" aria-label="按采集先后排列的人体最高分，橙色虚线表示百分之三十检测门槛">']
 for q in (0,.3,.6,.9):
  line='stroke="#bd5126" stroke-dasharray="6 5"' if q==.3 else 'stroke="#dde6e4"'
  out.append(f'<path {line} d="M 41,{y(q)} H 722"/><text x="31" y="{y(q)+5}" text-anchor="end">{q:.0%}</text>')
 for name,values,color in series:
  pts=" ".join(f'{x(i):.1f},{y(v):.1f}' for i,v in enumerate(values))
  out.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="2.3" stroke-linejoin="round"/>')
  for i,v in enumerate(values):
   out.append(f'<circle cx="{x(i)}" cy="{y(v)}" r="3.8" fill="{color}" stroke="white"><title>{name} · 第 {i+1} 帧 · {v:.1%}</title></circle>')
 for i in range(n):
  if i in (0,n-1) or (i+1)%5==0 and n-i>2:
   out.append(f'<text x="{x(i)}" y="174" text-anchor="middle">{i+1}</text>')
 out.append('</svg>')
 return ''.join(out)
chart1=plot([("真车试弧",[float(x["best_person_score"]) for x in frames],"#27659c")])
chart2=plot([("全图",[float(x["full_raw"]) for x in paired],"#27659c"),("中央",[float(x["crop_raw"]) for x in paired],"#06735b")])

final=traces[-1]
write('stages.csv','segment frames selected median_inference_ms max_prev_capture_to_next_finish_ms over850 gaps verified unconfirmed',traces)
d=read("final_static.csv")
size={(r["detector_size"],r["detector_height"]) for r in d}
assert size=={('416','256')}
print("static",collections.Counter(r["check"] for r in d))
force=read('forced_check.csv')
gaps=[float(r["prev_capture_to_finish_ms"]) for r in force[1:]]
assert len(gaps)==39 and sum(g>850 for g in gaps)==1
unique=collections.Counter(r['check'] for r in d)
usable=sum(r['check'] in ('normal','verified') and float(r['selected_score'] or 0)>0 and r['person_count']=='1' for r in d)
print('single',usable)
p2=read('paired_verify192.csv')
med=lambda key:st.median(float(r[key]) for r in p2)
assert len(p2)==34
assert all(int(r["narrow_count"])==1 for r in p2)
assert abs(delay-68.889)<.01 and abs(recovery-41.902)<.01
write('timeline.csv','trial_s utc event reason base_link_state base_reset_count arc_reason arc_radius_m frame_seq selected_score wheel_cmd_left_mm_s wheel_cmd_right_mm_s',[
 r for i,r in enumerate(rows) if r['event'] or not i or any(r[k]!=rows[i-1][k] for k in ('base_link_state','base_mode','arc_radius_m','arc_reason'))])
html=f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>坐姿手控圆弧 · 2.20 米复测</title>
<style>html{{background:#eef4f2;color:#163735;font:16px/1.65 system-ui,"Microsoft YaHei",sans-serif}}body{{max-width:840px;margin:20px auto;padding:0 13px}}header,section{{background:white;padding:clamp(16px,3vw,28px);margin:14px 0;border:1px solid #d4e0dc;border-radius:14px}}h1,h2,p{{margin:0 0 11px}}p:last-child{{margin:0}}h1{{font-size:clamp(1.45rem,3vw,2rem)}}h2{{font-size:1.16rem}}small,footer{{color:#475e5c}}.note{{color:#943e18}}.blue{{color:#27659c}}.green{{color:#06735b}}svg{{display:block;width:100%;margin:8px 0}}text{{font-size:13px;fill:#445d60}}table{{border-collapse:collapse;width:100%;font-size:.92em;margin:12px 0}}th,td{{text-align:left;vertical-align:top;padding:7px;border-bottom:1px solid #d7e4dc}}th{{font-weight:600;background:#eef5f1}}td:first-child{{white-space:nowrap}}code{{font-size:.88em;overflow-wrap:anywhere}}@media print{{section,header{{break-inside:avoid}}body{{margin:0}}}} </style>
<header><small>移动照明机器人　/　2026-12-18 UTC　/　IMX708 · Roomba 675</small>
<h1>坐姿试弧锁定成功，起步前丢失目标</h1>
<p>设定半径 <b>2.20 m</b>，计划右侧短弧约 10 cm，轮速上限 25 mm/s。只试一次。两轮没有收到非零速度指令，编码器读数保持在 2 和 4。</p>
<p class="note"><b>平移 0 mm　·　车身转角 0°　·　圆弧精度未测</b></p>
</header>
<section><h2>01　为什么没有走起来</h2>
<p>第一版修复后，17 个独立识别结果中 13 个选中人体。第 14 帧的框高从 223 缩到 163 像素，此后连续三帧的最高分仅为 16.5%、22.0%、29.0%。低于 30% 的检测门槛，控制程序在下发轮速前结束。</p>
{chart1}
<small><b class="blue">蓝线</b> 表示按时间排序的最高原始人体分数。<b class="note">橙色虚线</b> 表示 30% 门槛。每次曝光只计一次。</small>
<table><thead><tr><th>时间</th><th>实验记录</th></tr></thead><tbody>
<tr><td>0.0 s</td><td>第一个标记。随后 SwitchBot 按键一次，约 5.8 s 记录到唤醒发送时间。</td></tr>
<tr><td>74.7 s</td><td>收到车身软复位标记，距离唤醒发送 {delay:.2f} s。此时没有发出行驶指令。</td></tr>
<tr><td>116.6 s</td><td>回包恢复，距复位 {recovery:.2f} s。其后等待车身稳定。</td></tr>
<tr><td>136.5 s</td><td>切入圆弧。相机水平指令 31°，俯仰从 −21° 调到 −15.4°。灯头与推杆未动。</td></tr>
<tr><td>143.7 s</td><td>首次采样到半径锁定为 2.20 m。半径沿用现场估值，未独立测量。</td></tr>
<tr><td>144.0 s</td><td>试走程序发出停车指令，约 0.5 s 后释放控制。未重新按键起步。</td></tr>
</tbody></table>
<p>圆弧模式 80 个底盘采样点中，近障和碰撞均为零，车身持续在线。画面年龄最大采样值 713 ms，主检测全程 416×256。由于车轮未前进，平铺纸张能否被正确通过尚未验证。</p></section>
<section><h2>02　改变取景后的同帧对照</h2>
<p>底盘、云台均静止时，分别在同一曝光的全图和中央区域运行检测。<b class="blue">全图检出 9/31</b>，<b class="green">中央取景检出 31/31</b>。两种取景用同一个 30% 门槛。</p>
{chart2}
<small>这是试弧后另采集的 31 帧。试弧记录只保留检测数据，无法把丢失的三帧原图复原。这里的检出数不等于身份识别正确数或行驶成功率。</small>
<p>更新后的规则用三帧人体框高度选择取景。在已发布的 17 帧中逐个滑动三帧窗口，原规则在 15 组中有 2 组会选中央区域，新规则有 15 组。初始探测帧没有保存，这一项模拟的是不同起点。取景一经选定，在本次识别期间保持固定。多人或人体框靠近裁剪边缘时保留全图。</p></section>
<section><h2>03　最终识别程序的静止验证</h2>
<p>主检测固定 416×256，副检测固定 256×192。当前帧框高不足近期中位数的 80% 时，副检测只复核同帧、保留全部高度的区域，坐标映射回原图。复核不通过就让本帧失效。过期或丢失目标后不沿用上一帧驱动车轮。</p>
<table><thead><tr><th>核对项</th><th>结果</th></tr></thead><tbody>
<tr><td>历史框回放</td><td>重现上次 288 → 256 → 288 切换。固定主检测后无切换。历史框的镜像复核正反例使用合成的第二次检测结果。</td></tr>
<tr><td>原图回放</td><td>6 张坐姿图均检出，6 张空场图均未报人。样本限于当前房间。</td></tr>
<tr><td>同帧二次推理</td><td>34 帧里，原复核耗时中位数 {med('mirror_ms'):.1f} ms，缩小复核范围后 {med('narrow_ms'):.1f} ms。这批画面没有出现短框，属于运算耗时对照。</td></tr>
<tr><td>强制每帧复核</td><td>40 帧，39 个相邻间隔中 1 个超过 850 ms，最高 {max(gaps):.0f} ms。</td></tr>
<tr><td>最终识别循环</td><td>树莓派独立进程读取同一相机，{final['frames']} 帧中选中 {final['selected']} 帧。其中单人且正常或复核成功 {usable} 帧。复核成功 {final['verified']}，复核失败 {final['unconfirmed']}，多人候选 {unique['multiple']}，未检出 {unique['missing']}。</td></tr>
<tr><td>最终循环时效</td><td>推理中位数 {final['median_inference_ms']:.1f} ms。{final['gaps']} 个间隔中 {final['over850']} 个超时，最长 {final['max_prev_capture_to_next_finish_ms']:.0f} ms。阈值仍为 850 ms。</td></tr>
<tr><td>自动化测试</td><td>303 项通过。驾驶台 252、网页 36、网络 7、云台控制 5、感知模块 3。</td></tr>
</tbody></table>
<p>相邻间隔按上一帧的采集时刻到下一帧结果完成时刻计算，可提示旧观测是否可能在新结果到达前过期。静止验证不包含底盘运动和网页控制延迟。时间段不同的试跑不能直接比较检出率。</p>
<p class="note">实车试弧后只做了静态取景验证和离线控制回放，没有再行驶。下一次需要实车验证从原地对齐进入切线行驶的过程，并独立量距，才能评估半径偏差。</p></section>
<section><h2>04　半秒定位保持的离线回放</h2>
<p>仅对已经按住的圆弧生效。每次接收到新的有效定位，重新计时 500 ms。短暂空帧或低分期间保留上一次世界坐标，继续用实时底盘里程计算转向。触屏续按、重复画面和连续空帧均不能更新时间。按键、定位和相机时限中最早到期的一项决定停车时间。</p>
<table><thead><tr><th>试验时刻</th><th>模拟已按住时的状态</th></tr></thead><tbody>
<tr><td>143.803 s</td><td>采样到最后一帧有效人体，编号 3476，分数 41.7%。</td></tr>
<tr><td>144.105 s</td><td>3478 帧没有检出。沿用上次定位，剩余约 198 ms。</td></tr>
<tr><td>144.303 s</td><td>3481 帧仍未检出，位置时限到达。即使按键仍在续发，也不能继续授权轮速。</td></tr>
<tr><td>144.403 s</td><td>10 Hz 回放的下一次采样已显示超时停车。底盘另有独立的指令截止时间。</td></tr></tbody></table>
<p>回放用真实画框、曝光时间、相机指令与静止轮轴里程，位置到达时间按 10 Hz 首次采样近似。只有按住动作是模拟输入。真实试弧尚未起步，因此不会因这条规则凭旧位置自动启动。虚拟串口测试也覆盖了半秒内重新检出、松手、近障和旧按压重放。</p>
<p>页面显示剩余时间，后续记录的 <code>arc_using_last</code> 与 <code>arc_position_left_ms</code> 可区分沿用位置和新观测。实际试弧早于这次更新，原始 CSV 保留原字段。</p></section>
<footer>采集编号 20261218T223330Z-778da20d　·　{len(samples)} 条定时采样，{len(rows)-len(samples)} 条事件　·　漏采 0，丢弃事件 0<br>数据包内的 arc_all.csv 包含唤醒、复位、锁定及停车过程，trial_frames.csv 按曝光编号去重。图表横轴按帧排序。</footer></html>"""
(folder/"report.html").write_text(html,encoding="utf-8")
files=["report.html","arc_all.csv","trial_frames.csv","timeline.csv","hold_replay.csv","paired_views.csv","paired_orientation.csv","window_replay.csv","photo_replay.csv","switch_replay.csv","timing_comparison.csv","stages.csv","candidate_acquire.csv","final_candidate.csv","deployed_static.csv","paired_verify.csv","paired_verify192.csv","forced_check.csv","final_static.csv"]
with zipfile.ZipFile(folder/'arc_220_seated.zip','w',compression=zipfile.ZIP_DEFLATED) as z:
 for f in files:z.write(folder/f,arcname=f)
with zipfile.ZipFile(folder/'arc_220_seated.zip') as z:
 assert z.testzip() is None and len(z.namelist())==len(files)
print(len(files), (folder/'arc_220_seated.zip').stat().st_size)
