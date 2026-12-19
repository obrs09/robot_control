from pathlib import Path
import numpy as np
import csv,json,math
out=Path(__file__).resolve().parent if '__file__' in globals() and __file__!='<stdin>' else Path('outputs/experiment_F_20261204')
def read(p):
 with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def save(name,rows):
 with (out/name).open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader()
  for row in rows:w.writerow({k:round(float(v),6) if isinstance(v,(float,np.floating)) else v for k,v in row.items()})
def col(rows,k):return np.array([float(r[k]) if r.get(k) not in (None,'') else np.nan for r in rows])
def rms(x):return np.sqrt(np.mean(np.square(x)))
p=out/'paired'
meta=json.loads((p/'run.json').read_text())

rows=read(p/'telemetry.csv');samples=[r for r in rows if r['row_type']=='sample']
print('events',[(r['event'],r['elapsed_s']) for r in rows if r['row_type']=='event'])
assert all(r['base_online']=='0' and r['lift_direction']=='0' and r['wheel_cmd_left_mm_s']==r['wheel_cmd_right_mm_s']=='' for r in samples)
obs=read(p/'observation.csv')
bright=read(p/'brightness.csv') if (p/'brightness.csv').exists() else []
stamps={it['phase']:it['stamp'] for it in meta['phases']}
print('sizes',len(samples),len(obs),len(bright),'gaps',max(col(samples,'missed_samples')),max(col(samples,'dropped_events')))

assert meta['complete'] and meta['after']['control']=='free' and not any(meta['after']['enabled']) and not meta['after']['pending'] and meta['after']['static']==meta['initial'] and meta['after']['live'] and meta['after']['sync']=='off'
assert len(set(r['frame'] for r in bright))==len(bright)
assert len(samples)==762 and max(col(samples,'missed_samples'))==max(col(samples,'dropped_events'))==0
assert all(r['base_mode']=='manual' and r['vision_mode']=='follow' and r['target']=='face' for r in samples)
summary=[];traces=[];brightness=[];updates=[]
for k,end in [('fixed','switch'),('parallel','end')]:
 low,high=stamps[k],stamps[end]
 ss=[r for r in samples if low<=float(r['monotonic_s'])<high]
 assert all(r['sync_mode']==('parallel' if k=='parallel' else 'off') and all(r[j]=='1' for j in ('lamp_pan_enabled','lamp_tilt_enabled','camera_pan_enabled','camera_tilt_enabled')) for r in ss)
 t=col(ss,'monotonic_s')-low
 x=col(ss,'camera_pan_cmd_deg');u=col(ss,'lamp_pan_cmd_deg')
 y=-col(ss,'camera_tilt_cmd_deg');v=col(ss,'beam_est_elevation_deg')
 e=np.abs(x-u)
 assert np.max(abs(y-v))<1e-5 and np.ptp(y)==0
 obs2=[r for r in obs if r['phase']==k]
 other_rms=rms(col(obs2,'cam_pan')-col(obs2,'lamp_pan'))
 f={int(r['frame_seq']):r for r in samples if r['frame_seq'] and low<=float(r['capture_s'])<high}
 hits={i:r for i,r in f.items() if r['faces']=='1' and r['box_left_px']}
 dx=(col(hits.values(),'box_left_px')+col(hits.values(),'box_right_px'))/2-576
 dy=(col(hits.values(),'box_top_px')+col(hits.values(),'box_bottom_px'))/2-324
 br=[r for r in bright if low<=float(r['capture_s'])<high]
 assert all(int(r['frame']) in hits and abs(float(r['capture_s'])-float(hits[int(r['frame'])]['capture_s']))<.003 for r in br)
 g=col(br,'face_mean');md=col(br,'face_median')
 for i in range(len(ss)):
  traces.append(dict(mode=k,phase_s=t[i],camera_pan_deg=x[i],lamp_pan_deg=u[i],pan_abs_gap_deg=e[i],camera_elev_deg=y[i],lamp_elev_deg=v[i]))
 for r in br:brightness.append(dict(mode=k,phase_s=float(r['capture_s'])-low,**r))
 changes=np.flatnonzero(np.diff(x)!=0)+1
 if k=='parallel':
  for i,j in zip(changes,[*changes[1:],len(t)]):
   indices=np.flatnonzero(e[i:j]<=1)
   updates.append(dict(time_s=t[i],step_deg=x[i]-x[i-1],gap_at_first_sample_deg=e[i],sampled_catchup_ms=1000*(t[i+indices[0]]-t[i]) if len(indices) else None))
 stat=dict(mode=k,duration_s=high-low,samples=len(ss),camera_pan_min=x.min(),camera_pan_max=x.max(),lamp_pan_min=u.min(),lamp_pan_max=u.max(),cam_steps=len(changes),pan_rms_deg=rms(e),pan_gap_median_deg=np.median(e),pan_gap_p95_deg=np.percentile(e,95),pan_gap_peak_deg=max(e),within_one_count=int(sum(e<=1)),within_one_pct=100*np.mean(e<=1),cross_check_rms_deg=other_rms,estimated_elevation_deg=y[0],face_frames=len(hits),unique_frames=len(f),face_rate_pct=100*len(hits)/len(f),median_image_error_px=np.median(np.hypot(dx,dy)),matched_gray_frames=len(g),face_gray_mean=g.mean(),face_gray_sd=g.std(ddof=1),face_gray_cv_pct=100*g.std(ddof=1)/g.mean(),face_median_cv_pct=100*md.std(ddof=1)/md.mean())
 summary.append(stat)
 print(k,' '.join(str(key)+'='+str(round(float(val),4)) for key,val in stat.items() if key!='mode'))
save('summary.csv',summary);save('pan.csv',traces);save('matched_brightness.csv',brightness);save('steps.csv',updates)
fixed,par=summary
print('rms reduction',100*(1-par['pan_rms_deg']/fixed['pan_rms_deg']),'catch-up',np.round(col(updates,'sampled_catchup_ms')))
def chart(english):
 def tr(zh,eng):return eng if english else zh
 ink='#142f44';muted='#4e6575';teal='#007866';blue='#2356b5';amber='#9e5616';line='#d8e0e7'
 a=['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="790" viewBox="0 0 1200 790"><rect width="1200" height="790" fill="white"/><g font-family="Segoe UI, Microsoft YaHei, sans-serif">']
 def rect(x,y,w,h,c,r=0):a.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{c}" rx="{r}"/>')
 def txt(x,y,t,size=16,c=ink,w=400,anc='start'):a.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{w}" fill="{c}" text-anchor="{anc}">{t}</text>')
 def seg(x,y,u,v,c=line,w=1,dash='none'):a.append(f'<line x1="{x}" x2="{u}" y1="{y}" y2="{v}" stroke="{c}" stroke-width="{w}" stroke-dasharray="{dash}"/>')
 def dot(x,y,c,rad=5,white=False):a.append(f'<circle cx="{x}" cy="{y}" r="{rad}" fill="{("white" if white else c)}" stroke="{c if white else "white"}" stroke-width="2"/>')
 txt(43,38,tr('实验 F    /    单侧往返    •    人脸追踪    /    720 个对照采样点','EXPERIMENT F     /     ONE-SIDED STEPS     •     FACE TRACKING     /     720 COMPARISON SAMPLES'),15,teal,700)
 txt(43,84,tr('平行联动时，相机和灯头的水平指令更接近','Parallel control brought the two pan commands closer together'),32,ink,700)
 txt(43,119,tr('两段均启用相机人脸追踪。灯头先固定在初始对准方向，再切换为平行联动。各图时间从该段开始计算。','Face tracking stayed active. The lamp held its initial direction before switching to parallel control. Time restarts in each panel.'),16,muted)
 for start,color,label,dash in [(52,blue,tr('相机水平指令','Camera pan'),'none'),(298,teal,tr('灯头水平指令','Lamp pan'),'7 4')]:
  seg(start,153,start+43,153,color,3,dash)
  txt(start+54,159,label,16,ink,600)
 txt(1153,159,tr('两组标称仰角均为 44.1°','Nominal elevation held at 44.1°'),16,muted,400,'end')
 for i,(key,name,stat) in enumerate([('fixed',tr('固定灯光','Fixed lamp'),fixed),('parallel',tr('平行联动','Parallel control'),par)]):
  top=211+i*224
  txt(46,top-15,name,19,ink,700)
  txt(821,top-15,tr('水平角指令 / °','Pan command / °'),14,muted,400,'end')
  def X(t):return 89+18.25*t
  def Y(z):return top+149-(z-5)*7.3
  for z in [5,10,15,20,25]:
   seg(89,Y(z),819,Y(z),line)
   txt(75,Y(z)+5,str(z),15,muted,400,'end')
  for ts in range(0,41,5):txt(X(ts),top+171,str(ts)+'s',14,muted,400,'middle')
  sub=[r for r in traces if r['mode']==key]
  for colname,color,dash,thick in [('camera_pan_deg',blue,'none',3.4),('lamp_pan_deg',teal,'7 4',2.6)]:
   pp=' '.join(f'{X(r["phase_s"]):.1f},{Y(r[colname]):.1f}' for r in sub)
   a.append(f'<polyline points="{pp}" stroke="{color}" stroke-width="{thick}" stroke-dasharray="{dash}" stroke-linejoin="round" fill="none"/>')
  rect(856,top-19,302,190,'#f0f5f6',12)
  txt(877,top+13,tr('水平指令差的均方根','RMS pan command gap'),16,muted,600)
  txt(877,top+54,f"{stat['pan_rms_deg']:.2f}°",34,ink if not i else teal,700)
  txt(877,top+90,tr('差值在 1° 以内','Within 1°'),16)
  txt(1136,top+90,f"{stat['within_one_pct']:.1f}%",19,ink,700,'end')
  txt(877,top+123,tr('脸部灰度变异系数','Facial grayscale CV'),16)
  txt(1136,top+123,f"{stat['face_gray_cv_pct']:.2f}%",18,ink,700,'end')
  txt(877,top+151,tr('脸部灰度均值','Mean facial gray level'),16)
  txt(1136,top+151,f"{stat['face_gray_mean']:.1f}",18,ink,700,'end')
 rect(42,637,1116,81,'#ebf6f2',10)
 txt(60,669,tr('两组的水平指令差均方根相差 83.1%，脸部亮度变异系数仅相差 0.40 个百分点。','The RMS command gap fell by 83.1%. Facial brightness CV differed by only 0.40 percentage points.'),18,teal,700)
 txt(60,697,tr('两段动作幅度与持续时间略有不同。固定灯光约 38 秒，平行联动约 34 秒。','Motion and timing varied slightly. The fixed phase lasted about 38 s and the parallel phase about 34 s.'),16,ink)
 txt(43,759,tr('无轴角回读或独立照度计。曲线为控制器报告的角度，画面灰度还受相机处理、脸部朝向和环境光影响。','Angles are controller commands. No shaft or lux measurements were taken. Camera processing, pose and ambient light affect grayscale.'),15,muted)
 a.append('</g></svg>')
 return ''.join(a)
for lang in ['zh','en']:(out/f'comparison_{lang}.svg').write_text(chart(lang=='en'),encoding='utf-8')

def trdata(k):
 arr=[r for r in traces if r['mode']==k]
 grey=[r for r in brightness if r['mode']==k]
 return dict(points=[[round(float(r[tag]),3) for tag in ['phase_s','camera_pan_deg','lamp_pan_deg','pan_abs_gap_deg']] for r in arr],light=[[round(float(r[tag]),3) for tag in ['phase_s','face_mean']] for r in grey])
data=[trdata(k) for k in ('fixed','parallel')]
html="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>实验 F · 固定灯光与相机灯头平行联动</title>
<style>*{box-sizing:border-box}body{margin:0;background:#f3f6f7;color:#142f44;font:16px/1.7 "Segoe UI","Microsoft YaHei",sans-serif}main{max-width:1100px;margin:auto;padding:20px}section,header{background:white;border-radius:16px;padding:26px;margin:15px 0}h1,h2,h3{line-height:1.4;margin:0 0 14px}h1{font-size:30px}h2{font-size:22px}h3{font-size:18px}p{margin:8px 0}small,.muted{color:#526975}strong,.eyebrow{color:#007866}.eyebrow{font-weight:700;letter-spacing:1px}svg{width:100%;height:auto;display:block}button{font:inherit;font-size:14px;cursor:pointer;border:1px solid #c6d4db;border-radius:7px;background:white;color:#183649;padding:5px 10px;margin:3px}button[aria-pressed=true]{color:white;background:#007866;border-color:#007866}.wrap{overflow:auto}table{border-collapse:collapse;white-space:nowrap;font-variant-numeric:tabular-nums;width:100%;text-align:right}td,th{padding:7px 10px;border-bottom:1px solid #dfe7eb}td:first-child,th:first-child{text-align:left}th{background:#edf2f6}tr.flat{background:#fff3e1}#scene{position:relative;margin:14px auto 5px}img{display:block;width:100%}.box{position:absolute;left:40.712%;width:13.542%;height:8.642%;outline:2px solid #6affdc}.box b{position:absolute;right:104%;font-size:13px;color:#143448;background:#6affdc;top:0;padding:1px 6px}#stats{font-variant-numeric:tabular-nums}#title{margin-top:14px}@media(max-width:640px){main{padding:5px}section,header{padding:14px}h1{font-size:24px}.chart svg{min-width:780px}.box b{font-size:11px}}.readings{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:9px;margin-top:12px}.reading{padding:14px 12px;background:#edf4f6;border-radius:10px}.reading b{display:block;font-size:21px;line-height:1.5}input{width:100%;accent-color:#007866}.chart svg{min-width:950px}#bars{max-width:100%;height:150px;display:block}.note{background:#f2f6f8;padding:12px 16px;border-radius:8px}tr:last-child{background:#f1f8f6}</style>
<main><header><div class="eyebrow">移动照明机器人　/　实验 F · 房间灯开启　/　2026-12-04</div>
<h1>相机转向时，灯头能跟上吗？</h1>
<p><strong>水平指令跟随效果明显，脸部亮度的改善有限。</strong> 联动后，水平指令差的均方根从 7.01° 降至 1.18°。两组脸部灰度的变异系数分别为 6.95% 和 6.55%，平均灰度反而略有下降。</p>
<p>受房间空间限制，受试者始终面向相机，只向较宽的一侧横移再回到原位。相机采用 YuNet 人脸追踪。灯头先保持初始对准方向，随后自动切换为平行联动。两段连续进行，未按相同步频或位置严格配对。</p></header>
<section><div class="wrap chart">FIGURE_HERE</div>
<h2>逐点查看相机和灯头指令</h2>
<button type="button" onclick="pick(0)">固定灯光</button><button type="button" onclick="pick(1)">平行联动</button>
<div id="readout" class="readings"></div><input id="second" type="range" min="0" max="339" value="0" aria-label="按时间查看指令" oninput="update()"><small>每个位置是一次设备采样。瞬时差值较大时，灯头可能正在追赶刚刚变化的相机指令。</small>
<h2>同帧匹配的脸部亮度</h2><div class="wrap"><svg id="gr" viewBox="0 0 960 238" style="min-width:680px" role="img" aria-label="脸部灰度时间序列"></svg></div>
<p>上图与滑块使用同一时间轴。每个圆点代表一张按帧号和采集时间匹配的原始预览帧，灰度取人脸框中央宽高各 60% 的区域。图中只保留数字。没有将检测器输出的标注框叠加到画面上测亮度。</p></section>
<section><h2>两组对照</h2>
<div class="wrap"><table><thead><tr><th>指标</th><th>固定灯光</th><th>平行联动</th></tr></thead><tbody>
<tr><td>有效时长</td><td>37.96 s</td><td>34.03 s</td></tr>
<tr><td>相机水平指令范围</td><td>6.7° 至 24.1°</td><td>6.8° 至 23.0°</td></tr>
<tr><td>灯头水平指令范围</td><td>固定 11.9°</td><td>6.8° 至 23.0°</td></tr>
<tr><td>水平指令差在 1° 以内</td><td>10/380</td><td>322/340</td></tr>
<tr><td>水平指令绝对差 P95</td><td>11.1°</td><td>1.4°</td></tr>
<tr><td>最大瞬时水平指令差</td><td>12.2°</td><td>10.0°</td></tr>
<tr><td>记录中有单张脸的独立帧</td><td>218/225（96.9%）</td><td>192/199（96.5%）</td></tr>
<tr><td>脸框中心距画面中心的中位数</td><td>36.8 px</td><td>34.5 px</td></tr>
<tr><td>匹配到亮度的帧数</td><td>213</td><td>185</td></tr>
<tr><td>脸部灰度均值 ± 样本标准差</td><td>132.26 ± 9.19</td><td>129.84 ± 8.51</td></tr></tbody></table></div>
<p>联动段有 18 次可观测的相机水平指令变化。以首次观察到变化为起点，18 次都在同一采样点或随后约 0.2 秒内观察到灯头指令差收回至 1° 以内。采样间隔约 0.1 秒，读数无法说明电机实际何时停稳。固定灯光本来就不会随相机转动，组间差值不能解读为实物瞄准精度提升。</p>
<p>推杆没有高度参考，本轮仅测平行模式。两组相机和灯头的标称仰角均维持在 44.1°，没有验证动态俯仰跟随。相机与灯头存在安装高度差，平行指向不保证光束中心落在脸上。若要验证照明收益，可在固定房间照明、固定曝光下，用独立设备重复测量同一条路线。</p></section>
<section><h2>数据与设备状态</h2><p>树莓派记录了 762 次约 10 Hz 的设备采样，扣除准备、切换等时段后用于比较的有 720 次，未报告漏采或事件丢失。另一份不等间隔状态记录复算得到水平指令差均方根 7.00° 与 1.29°，变化方向一致。检测帧按曝光时刻分组并去重。全程匹配 419 帧亮度，正式比较使用 398 帧。背光、相机处理和脸部朝向均会影响灰度，不能将其直接换算为照度。</p>
<p>底盘保持手动模式且离线，轮速无反馈。推杆方向一直为零。结束时相机水平 0°、俯仰指令 −30°，灯头双轴指令 0°。四轴已释放，灯光同步关闭，驾驶台恢复人体目标选项和实时预览。本次没有保存照片或视频。</p></section></main>
<script>const data=DATA_HERE;let mode=1;const el=id=>document.getElementById(id);function pick(i){mode=i;document.querySelectorAll('button').forEach((b,j)=>b.setAttribute('aria-pressed',String(i===j)));el('second').max=data[i].points.length-1;el('second').value=14;update()}
function update(){const d=data[mode],v=d.points[+el('second').value];const vals=[['时间',v[0].toFixed(1)+' s'],['相机水平',v[1].toFixed(1)+'°'],['灯头水平',v[2].toFixed(1)+'°'],['绝对差',v[3].toFixed(1)+'°']];el('readout').innerHTML=vals.map(([k,v])=>'<div class="reading">'+k+'<b>'+v+'</b></div>').join('');let chart='';let X=t=>60+22*t,Y=g=>207-(g-80)*1.7;for(let y=80;y<=180;y+=20)chart+='<path d="M60 '+Y(y)+'H940" stroke="#d7e1e5"/><text x="20" y="'+(Y(y)+4)+'" fill="#456">'+y+'</text>';for(let t=0;t<=40;t+=5)chart+='<text x="'+X(t)+'" y="230" text-anchor="middle" fill="#456">'+t+'s</text>';el('gr').innerHTML=chart+d.light.map(r=>'<circle cx="'+X(r[0])+'" cy="'+Y(r[1])+'" r="2.7" fill="#007866"/>').join('')+'<path d="M'+X(v[0])+' 20V210" stroke="#cb7118" stroke-width="2"/>'}pick(1)</script></html>"""
(out/'view.html').write_text(html.replace('FIGURE_HERE',chart(False)).replace('DATA_HERE',json.dumps(data,separators=(',',':'))),encoding='utf-8')

