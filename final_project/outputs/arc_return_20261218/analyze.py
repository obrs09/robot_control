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
def latest_stamp(field):
 return max((float(r[field]) for r in samples if r[field]),default=None)
start=latest_stamp("base_wake_sent_s")
reset=latest_stamp("base_last_reset_s")
back=latest_stamp("base_recovered_s")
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

plan=json.loads('[{"m":9,"kind":"arc","direction":"ccw","radius":2.2,"goal":245,"speed":50,"outcome":"leg limit 231.0","still":true},{"m":11,"kind":"align","direction":"cw","radius":2.2,"goal":0,"speed":50,"outcome":"time bound 0","still":true},{"m":13,"kind":"left","direction":"left","radius":null,"goal":143,"speed":38,"outcome":"distance bound","still":true},{"m":15,"kind":"arc","direction":"cw","radius":2.2,"goal":240,"speed":50,"outcome":"guard 0.7","still":true},{"m":17,"kind":"arc","direction":"cw","radius":2.2,"goal":210,"speed":50,"outcome":"leg limit 200.1","still":true},{"m":19,"kind":"right","direction":"right","radius":null,"goal":175,"speed":38,"outcome":"motion bound","still":true},{"m":21,"kind":"arc","direction":"ccw","radius":2.2,"goal":265,"speed":50,"outcome":"guard 22.2","still":true},{"m":23,"kind":"arc","direction":"ccw","radius":2.2,"goal":210,"speed":50,"outcome":"leg limit 193.6","still":true},{"m":25,"kind":"left","direction":"left","radius":null,"goal":174,"speed":38,"outcome":"distance bound","still":true},{"m":27,"kind":"arc","direction":"cw","radius":2.2,"goal":248,"speed":50,"outcome":"guard 12.9","still":true},{"m":29,"kind":"arc","direction":"cw","radius":2.2,"goal":198,"speed":50,"outcome":"guard 106.9","still":true},{"m":31,"kind":"right","direction":"right","radius":null,"goal":89,"speed":38,"outcome":"distance bound","still":true},{"m":33,"kind":"forward","direction":"forward","radius":null,"goal":140,"speed":48,"outcome":"distance bound","still":true},{"m":35,"kind":"right","direction":"right","radius":null,"goal":71,"speed":38,"outcome":"distance bound","still":true},{"m":37,"kind":"left","direction":"left","radius":null,"goal":16,"speed":32,"outcome":"distance bound","still":true},{"m":39,"kind":"arc","direction":"ccw","radius":2,"goal":230,"speed":50,"outcome":"controller halted or target changed 19.8","still":true},{"m":41,"kind":"arc","direction":"ccw","radius":2,"goal":180,"speed":50,"outcome":"preflight","still":true},{"m":43,"kind":"arc","direction":"ccw","radius":2,"goal":180,"speed":50,"outcome":"leg limit 161.4","still":true},{"m":45,"kind":"left","direction":"left","radius":null,"goal":178,"speed":38,"outcome":"distance bound","still":true},{"m":47,"kind":"right","direction":"right","radius":null,"goal":8,"speed":30,"outcome":"distance bound","still":true},{"m":49,"kind":"arc","direction":"cw","radius":2,"goal":222,"speed":50,"outcome":"leg limit 206.3","still":true},{"m":51,"kind":"right","direction":"right","radius":null,"goal":173,"speed":38,"outcome":"motion bound","still":true},{"m":53,"kind":"right","direction":"right","radius":null,"goal":39,"speed":34,"outcome":"distance bound","still":true},{"m":55,"kind":"left","direction":"left","radius":null,"goal":7,"speed":30,"outcome":"distance bound","still":true},{"m":57,"kind":"arc","direction":"ccw","radius":2,"goal":232,"speed":50,"outcome":"leg limit 214.1","still":true},{"m":59,"kind":"left","direction":"left","radius":null,"goal":170,"speed":38,"outcome":"distance bound","still":true},{"m":61,"kind":"arc","direction":"cw","radius":2,"goal":214,"speed":50,"outcome":"leg limit 204.9","still":true},{"m":63,"kind":"left","direction":"left","radius":null,"goal":85,"speed":36,"outcome":"distance bound","still":true},{"m":65,"kind":"forward","direction":"forward","radius":null,"goal":245,"speed":50,"outcome":"interlock","still":true},{"m":67,"kind":"forward","direction":"forward","radius":null,"goal":125,"speed":46,"outcome":"distance bound","still":true},{"m":69,"kind":"forward","direction":"forward","radius":null,"goal":202,"speed":46,"outcome":"distance bound","still":true},{"m":71,"kind":"right","direction":"right","radius":null,"goal":85,"speed":36,"outcome":"distance bound","still":true},{"m":73,"kind":"left","direction":"left","radius":null,"goal":9,"speed":30,"outcome":"distance bound","still":true},{"m":75,"kind":"arc","direction":"cw","radius":2.5,"goal":135,"speed":50,"outcome":"leg limit 118.9","still":true},{"m":77,"kind":"right","direction":"right","radius":null,"goal":110,"speed":36,"outcome":"distance bound","still":true},{"m":79,"kind":"right","direction":"right","radius":null,"goal":59,"speed":35,"outcome":"distance bound","still":true},{"m":81,"kind":"left","direction":"left","radius":null,"goal":7,"speed":30,"outcome":"distance bound","still":true},{"m":83,"kind":"arc","direction":"ccw","radius":2.5,"goal":236,"speed":50,"outcome":"controller halted or target changed 52.0","still":true},{"m":85,"kind":"arc","direction":"ccw","radius":2.5,"goal":166,"speed":50,"outcome":"leg limit 151.6","still":true},{"m":87,"kind":"left","direction":"left","radius":null,"goal":171,"speed":37,"outcome":"distance bound","still":true},{"m":89,"kind":"arc","direction":"cw","radius":2.5,"goal":190,"speed":50,"outcome":"leg limit 174.9","still":true},{"m":91,"kind":"right","direction":"right","radius":null,"goal":100,"speed":36,"outcome":"distance bound","still":true},{"m":93,"kind":"right","direction":"right","radius":null,"goal":63,"speed":35,"outcome":"distance bound","still":true},{"m":95,"kind":"arc","direction":"ccw","radius":2.5,"goal":205,"speed":50,"outcome":"leg limit 186.1","still":true}]')
def num(a,k,default=0):
 return float(a[k]) if a.get(k) else default
def ts(x): return num(x,'trial_s')
marks={int(x["reason"]):ts(x) for x in rows if x["event"]=="marker"}
parts=[];seg={}
for case in plan:
 m=case['m']
 if m not in marks or m+1 not in marks:continue
 t0,t1=marks[m],marks[m+1]
 raw=[r for r in rows if t0<=ts(r)<=t1]
 subset=[r for r in raw if r['row_type']=='sample' and r['encoder_left'] and r['encoder_right']]
 if not subset:continue
 pre,end=subset[0],subset[-1]
 assert len({x["odom_epoch"] for x in subset})==1
 d=encdist(pre,end)
 active=[r for r in subset if r["arc_direction"]]
 rolling=[r for r in active if r["arc_aligning"]=="0"] if case['kind']=="arc" else []
 ref=rolling[0] if rolling else None
 if ref and not any(r["arc_aligning"]=="1" for r in active):ref=pre
 arc_mm=encdist(ref,end)[2] if ref else 0
 after=[r for r in subset if r["arc_sweep_deg"] and r["arc_radius_m"]]
 angle=(num(after[-1],"arc_sweep_deg")-num(ref,"arc_sweep_deg")) if ref and after else 0
 action=[r for r in subset if num(r,'wheel_sent_left_mm_s') or num(r,'wheel_sent_right_mm_s')]
 wheelstop=[r for r in raw if r["event"] in ("drive_stop","arc_stop")]
 errs=list(dict.fromkeys(r["reason"] for r in raw if r["event"]=="arc_stop"))
 guards=list(dict.fromkeys(r["arc_guard"] for r in subset if r['arc_guard']))
 nblocks=sum(bool(num(r,"near_bits") or num(r,'bump_drop_bits')) for r in subset)
 qa=dict(**case,start_s=t0,end_s=t1,net_mm=d[2],yaw_deg=d[3],arc_mm=arc_mm,sweep_deg=round(angle,2),radius_model_min=min((num(r,"arc_estimated_m") for r in after),default=None),radius_model_max=max((num(r,"arc_estimated_m") for r in after),default=None),powered_s=round(ts(action[-1])-ts(action[0])+.1,2) if action else 0,first_motion_s=ts(action[0]) if action else None,
      num_near_bump_samples=nblocks,safety=' | '.join(guards),reason=' | '.join(errs),active_ms_peak=max((int(num(r,'frame_age_ms')) for r in active),default=None),bridge_samples=sum(r["arc_using_last"]=="1" for r in active),stopped=int(end['wheel_cmd_left_mm_s']=='0' and end['wheel_cmd_right_mm_s']=='0' and end['control_held']=='0' and end['zero_pending']=='0' and end['stop_unconfirmed']=='0'),odom_x_mm=end['odom_x_mm'],odom_y_mm=end['odom_y_mm'])
 if action and end['last_zero_ack_s'] and num(end,'last_zero_ack_s')>num(pre,'last_zero_ack_s'):
  qa['request_to_zero_echo_ms']=round(1000*(num(end,'last_zero_ack_s')-num(end,'last_zero_request_s')),2)
  qa['request_to_write_ms']=round(1000*(num(end,'last_zero_write_s')-num(end,'last_zero_request_s')),2)
 else:qa['request_to_zero_echo_ms']=qa['request_to_write_ms']=None
 parts.append(qa);seg[m]=subset
wcsv('parts.csv',' '.join(parts[0]),parts)
def label(p):
 if p['kind']=='forward' and any('直行左右轮' in r['last_zero_reason'] and num(r,'last_zero_request_s')>num(seg[p['m']][0],'monotonic_s') for r in seg[p['m']]):return "左右轮直行行程差超限"
 if p['reason']:return p['reason'].split('，')[0]
 v=p['outcome']
 if v.startswith('leg limit'):return '到达分段上限'
 if v.startswith('preflight'):return '未稳定锁定，未行驶'
 if v.startswith('controller') and any(int(r['people'] or 0)>1 for r in seg[p['m']] if r.get("arc_direction")):return '试验程序停，检测出多个人体框'
 if v.startswith('controller'):return '试验程序停，观测条件不满足'
 if v.startswith('distance bound'):return '达到移位或转角上限'
 if v.startswith('motion bound'):return '达到移动限值'
 if v.startswith('progress bound'):return '运动进度不足'
 if v.startswith('time bound'):return '达到时间上限'
 return v
for p in parts:p["stop_detail"]=label(p)
wcsv('parts.csv',' '.join(parts[0]),parts)
def add_groups(groups):
 totals=[]
 for name,radius,turn,idx in groups:
  data=[x for x in parts if x['m'] in idx]
  if not data:continue
  assert [x['m'] for x in data]==idx and all(x['kind']=='arc' and x['radius']==radius and x['direction']==turn for x in data)
  totals.append(dict(round=name,radius=radius,direction=turn,markers='+'.join(map(str,idx)),attempts=len(data),distance_cm=round(sum(x['arc_mm'] for x in data)/10,2),sweep_deg=round(sum(x['sweep_deg'] for x in data),2),max_single_cm=round(max(x['arc_mm'] for x in data)/10,2),completed=int(data[-1]['outcome'].startswith('leg limit')),guard_stops=sum(bool(x['reason']) for x in data),sensor_samples=sum(x['num_near_bump_samples'] for x in data),zero_confirmed=int(all(x['stopped'] for x in data))))
 wcsv('legs.csv',' '.join(totals[0]),totals)
 return totals

groups=[["A1",2.2,"ccw",[9]],["A1",2.2,"cw",[15,17]],["A2",2.2,"ccw",[21,23]],["A2",2.2,"cw",[27,29]],["B1",2,"ccw",[39,41,43]],["B1",2,"cw",[49]],["B2",2,"ccw",[57]],["B2",2,"cw",[61]],["C1",2.5,"cw",[75]],["C1",2.5,"ccw",[83,85]],["C2",2.5,"cw",[89]],["C2",2.5,"ccw",[95]]]
legs=add_groups(groups)
names={'ccw':'逆时针','cw':'顺时针','left':'向左原地转向','right':'向右原地转向','forward':'直行移位'}
other={'arc':'手控弧线','align':'圆弧对准'}
trials=[p for p in parts if p["kind"]=='arc']
assert sorted(q['m'] for q in trials)==sorted(i for g in groups for i in g[3])
def stats(xs):return ' / '.join(str(round(x,1)) for x in xs)
tot=sum(x["arc_mm"] for x in trials)/10
nstopped=sum(p['stopped'] and p['still'] for p in parts)
nclip=sum(p['completed'] for p in legs)
auto=sum(bool(x['reason']) for x in trials)
done=sum(x['attempts']==1 and x['completed'] for x in legs)
preflight=sum(x['outcome']=='preflight' for x in trials)
zero=[p["request_to_zero_echo_ms"] for p in parts if p['request_to_zero_echo_ms'] is not None]
only_arc=[r for p in trials for r in seg[p["m"]]]
print('summary',len(parts),nstopped,len(legs),nclip,done,round(tot,2),auto,preflight,len(zero),min(zero),statistics.median(zero),max(zero))
print('states',len(samples),len(rows),len(frames),sum(p['num_near_bump_samples'] for p in trials),max(num(r,'dropped_events') for r in samples),max(num(r,'lamp_pan_enabled')+num(r,'lamp_tilt_enabled')+abs(num(r,'lift_direction')) for r in samples))
print('trials',[(g['round'],g['direction'],g['distance_cm'],g['sweep_deg'],g['attempts'],g['completed']) for g in legs])
print('interruptions',[(p['m'],p['arc_mm'],p['stop_detail']) for p in trials if not p['outcome'].startswith('leg limit')])
labels={p['m']:p for p in parts}
bygroup={n:g[0] for g in groups for n in g[3]}
def esc(x):return html.escape(str(x))
def part_row(p):
 m=p['m'];kind=p['kind']
 name=other.get(kind,names[p['direction']])
 if kind in ('align','arc'):name+=' · '+names[p['direction']]
 timing=p['request_to_zero_echo_ms']
 return '<tr>'+''.join(f'<td>{esc(v)}</td>' for v in (m,bygroup.get(m,'—'),name,round(p['start_s'],1),round(p['net_mm']/10,2),round(p['yaw_deg'],1),round(p['arc_mm']/10,2) if kind=='arc' else '—',p['stop_detail'],round(timing,1) if timing!=None else '—','已确认' if p['stopped'] and p['still'] else '需核查'))+'</tr>'
def leg_row(g):
 bars=[]
 for k in g["markers"].split("+"):
  p=labels[int(k)]
  state='ok' if p["outcome"].startswith('leg limit') else 'warn'
  bars.append(f'<span class="{state}" title="第 {k} 号标记 · {p["arc_mm"]/10:.1f} cm · {esc(p["stop_detail"])}" style="width:{max(0,p["arc_mm"]/3):.3f}%"></span>')
 return f"""<tr><td>{g["round"]}</td><td>{g["radius"]:.2f} m</td><td>{names[g["direction"]]}</td><td><div class="track">{''.join(bars)}</div></td><td>{g["distance_cm"]:.1f}</td><td>{g["sweep_deg"]:+.1f}°</td><td>{g["max_single_cm"]:.1f}</td><td>{g["attempts"]}</td><td>{'完成' if g['completed'] else '提前停'}</td></tr>"""
def svg_path():
 points=[(num(r,'odom_x_mm'),num(r,'odom_y_mm')) for v in seg.values() for r in v]
 lo,hi=min(a for a,b in points),max(a for a,b in points)
 ylo,yhi=min(b for a,b in points),max(b for a,b in points)
 scale=min(670/(hi-lo),420/(yhi-ylo))
 def xy(x,y):return round(50+(x-lo)*scale,2),round(475-(y-ylo)*scale,2)
 items=[]
 for x in range(math.floor(lo/100)*100,math.ceil(hi/100)*100+1,100):
  a,b=xy(x,ylo);items.append(f'<path d="M{a},25V485" stroke="#dfeaee"/><text x="{a}" y="505" fill="#58706d" text-anchor="middle">{x}</text>')
 for y in range(math.ceil(ylo/100)*100,math.floor(yhi/100)*100+1,100):
  a,b=xy(lo,y);items.append(f'<path d="M40,{b}H748" stroke="#dfeaee"/><text x="31" y="{b+5}" fill="#58706d" text-anchor="end">{y}</text>')
 for p in parts:
  m=p['m']
  col={'A':'#2872ad','B':'#007c6a','C':'#995090'}.get(bygroup.get(m,'-')[0],'#c5bab1')
  pts=' '.join('{},{}'.format(*xy(num(r,'odom_x_mm'),num(r,'odom_y_mm'))) for r in seg[m])
  if p['kind']!='arc':extra=' stroke-dasharray="4 4" stroke-width="2"'
  else:extra=' stroke-width="3.1"'
  items.append(f'<polyline fill="none" stroke="{col}" stroke-linecap="round" {extra} points="{pts}"><title>#{m} {names[p["direction"]]} {esc(p["stop_detail"])}</title></polyline>')
  if p['kind']=='arc':
   a,b=xy(float(p['odom_x_mm']),float(p['odom_y_mm']))
   items.append(f'<circle cx="{a}" cy="{b}" r="4.2" stroke="white" fill="{col}"><title>#{m} {p["arc_mm"]/10:.1f} cm</title></circle>')
 return '<svg role="img" aria-label="编码器局部坐标记录" viewBox="-16 0 810 526" xmlns="http://www.w3.org/2000/svg">'+''.join(items)+'</svg>'
doc=f"""<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>手控圆弧实车往返 · 3 组半径</title>
<style>
*{{box-sizing:border-box}} body{{font:15px/1.7 "Segoe UI","Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums;background:#f4f6f3;color:#1c3530;margin:0}}
main{{max-width:1150px;margin:auto;padding:24px}}h1,h2,p{{margin:0 0 12px}}h1{{line-height:1.3;font-size:clamp(25px,4vw,39px)}}h2{{font-size:20px}}small,footer{{color:#526460}}strong{{color:#125c50}}.top{{letter-spacing:.1em;font-weight:650;color:#0c6758}}section,header{{margin:18px 0;background:white;border:1px solid #dae4df;border-radius:14px;padding:22px}}
.metrics{{display:grid;grid-template-columns:repeat(auto-fit,minmax(160px,1fr));gap:12px}}.metrics b{{display:block;color:#075d51;font-size:27px}}
.scroll{{overflow-x:auto}}table{{font-size:14px;border-collapse:collapse;min-width:860px;width:100%;white-space:nowrap;text-align:right}}td,th{{padding:9px 8px;border-bottom:1px solid #dfe6e1}}th{{color:#456359;background:#f6f8f5}}.track{{display:flex;background:#eef2ee;min-width:186px;height:12px;gap:0;overflow:hidden;border-radius:3px}}.ok,.warn{{display:block;box-shadow:inset -1px 0 white}}.ok{{background:#107968}}.warn{{background:#d88934}}svg{{width:100%;max-width:810px;display:block;margin:auto;font-size:13px}}a{{color:#165f92}}summary{{cursor:pointer;font-weight:700}}@media(max-width:660px){{main{{padding:9px}}section,header{{padding:14px}}}}@media print{{.scroll{{overflow:visible}}table{{min-width:0;font-size:10px}}td,th{{padding:3px}}.track{{min-width:85px}}section{{break-inside:avoid}}}}
</style><main><div class="top">MOVING LIGHT &nbsp; / &nbsp; ROOMBA 675 &nbsp; / &nbsp; 2026.12.18</div>
<header><h1>手控圆弧的双向实车测试</h1><p>室内同一坐姿目标。A 组沿用约 2.20 m，B、C 组移动车身后由现场分别复量约 2.00 m 和 2.50 m。每次起步前停车、采集新的人体观测并重新锁定。单段轮速指令上限 50 mm/s，实际轮速见记录。</p>
<div class="metrics"><div><b>{tot:.1f} cm</b>圆弧阶段累计行程</div><div><b>{done} / {len(legs)}</b>一次走完的方向段</div><div><b>{nclip} / {len(legs)}</b>含补测达分段上限</div><div><b>{nstopped} / {len(parts)}</b>操作后确认停车</div></div></header>
<section><h2>每轮两段，按实际先后排列</h2><p>每根条的满格为 30 cm。绿色表示达到本段停车上限，橙色表示中途停止。分段可以相加，不能当成一次连续完成。悬停查看对应标记。</p>
<div class="scroll"><table><thead><tr><th>组别</th><th>起始半径</th><th>方向</th><th>编码器估计弧长</th><th>共计 cm</th><th>扫角</th><th>最长连续 cm</th><th>尝试数</th><th>结束</th></tr></thead><tbody>{''.join(map(leg_row,legs))}</tbody></table></div>
<p><small>尝试数包括未能锁定的静止准备。达上限指完成该段低速短行程，含制动余量。出发点与返回点没有外部定位校验，C 组考虑鞋、桌腿和可用通道，往返长度分别设定。掉头和移位均单独记录。</small></p></section>
<section><h2>用轮编码器复原车轴走过的位置</h2><p><strong style="color:#2872ad">A · 2.20 m</strong>　<strong>B · 2.00 m</strong>　<strong style="color:#995090">C · 2.50 m</strong>　灰色虚线为转向及移位。两轴单位为毫米，格距 100 mm。彩色线含每次圆弧命令的微调，圆点是停车位置。</p>{svg_path()}
<p>两轮编码器同时决定图中位置和圆弧控制器的半径估计。原地转向、车轮打滑、左右轮差异都会积累误差。图中各段可用于检查运动方向和连续性，无法据此验证实际圆心、跟随精度或回到原位的误差。</p></section>
<section><h2>为什么会中断</h2>
<p>标记 11 的自动掉头只转了约 35.8°。两轮指令一度衰减至每秒 ±7 mm，编码器持续不动。随后用驾驶台手动原地转向补了约 143.7°。后续都将大角度掉头独立执行，弧线仍由手控圆弧模块控制。</p>
<p>标记 15、21 的人体框高度分别由约 214 px 降到 137 px、201 px 降到 72 px，复核未通过。标记 27、29 的停车原因为观测过期。两次相邻的新观测也出现了复核未通过，不能据此单独确定因果。单人试验中出现多个人体框时，试验程序另行停车。标记 39 和 83 正是这种情况。标记 41 未能稳定锁人，车轮静止。所有弧线试走一直保留车身保护。</p>
<p>弧线试走期间，10 Hz 记录中出现近障位或碰撞抬轮位的采样共 {sum(p["num_near_bump_samples"] for p in trials)} 条。标记 43 和 57 都出现了短时沿用上一次定位的记录，两个行驶段均达到预定上限。</p><p>标记 65 在直行移位约 16.8 cm 后因左右轮累计行程差过大停下。终点轮差约 2.8 cm。现场检查无异物后，后两段分别走了 13.0、20.4 cm，再由现场复量人与车的距离。</p>
<p>本次唤醒后约 {reset-start:.1f} 秒出现车身复位，约 {back-reset:.1f} 秒后恢复。所有试走都在恢复后进行。{len(zero)} 次有新停车回包的操作中，发出停车请求到收到零速回包的中位时间为 {statistics.median(zero):.0f} ms，最大为 {max(zero):.0f} ms。这个时间只反映指令确认。停车后另有重复读取编码器的静止检查。</p>
</section>
<section><details open><summary>逐段记录与停车确认</summary>
<div class="scroll"><table><thead><tr><th>标记</th><th>组别</th><th>动作</th><th>起点 s</th><th>净行程 cm</th><th>航向变化 °</th><th>弧长 cm</th><th>结束原因</th><th>回包 ms</th><th>停车</th></tr></thead><tbody>{''.join(map(part_row,parts))}</tbody></table></div></details>
<p><small>记录来自标记 8 开始的树莓派数据，约 10 Hz，{len(samples):,} 个采样点。每项操作从所列标记开始，在下一个标记前结束。正负净行程取左右轮有符号位移均值，计数按 16 位回绕展开，轮径 72 mm，每圈 508.8 计数，轮距 235 mm。含对准的尝试，弧长由首次进入弧线行驶的采样点起算至停稳，涵盖停车后剩余滑动。扫角来自驾驶台的估计，正为逆时针，负为顺时针。</small></p></section>
<footer>本地数据　<a href="legs.csv">分组统计</a>　<a href="parts.csv">操作明细</a>　<a href="motion.csv">底盘</a>　<a href="detections.csv">检测</a>　<a href="timeline.csv">事件</a>　<a href="arc_all.csv">原始采样与事件</a></footer></main></html>"""
(folder/'report.html').write_text(doc,encoding="utf-8")
