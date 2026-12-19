"""Experiment G. Run with Python 3 and NumPy next to the raw/ folder."""
from pathlib import Path
import csv, json, math
from html import escape
import numpy as np
out=Path(__file__).resolve().parent if '__file__' in globals() and __file__!='<stdin>' else Path('outputs/experiment_G_20261204')
raw=out/'raw'
labels=['idle','preview','person','face','record']
zh=['驾驶台空闲','实时预览','人体检测','人脸检测','人体检测 + 记录']
en=['Console idle','Camera preview','Person detection','Face detection','Person + recording']
def read(name):
 with (raw/name).open(encoding='utf-8-sig', newline='') as f:return list(csv.DictReader(f))
def save(name,data):
 with (out/name).open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader()
  for row in data:w.writerow({k:round(float(v),6) if isinstance(v,(float,np.floating)) else v for k,v in row.items()})
def col(rows,k):return np.array([float(r[k]) if r.get(k) else np.nan for r in rows])
def delta(rows,k):
 v=col(rows,k);return v[-1]-v[0]
def rate(rows,k,tk='t_s'):
 pairs=[r for r in rows if r[k] and r[tk]]
 if len(pairs)<2:return None
 vals=col(pairs,k)
 if (np.diff(vals)<0).any():raise ValueError((k,'counter reset'))
 return delta(pairs,k)/delta(pairs,tk)
def stats_for(key):
 samples=read(key+'.csv')
 ts=col(samples,'t_s');sec=ts[-1]-ts[0]
 assert len(samples)==121 and abs(sec-120)<1 and min(np.diff(ts))>0
 assert all(row['stationary_state']=='1' for row in samples)
 ticks=col(samples,'ticks');idle=col(samples,'idle')
 cpu=100*(1-np.diff(idle)/np.diff(ticks))
 mem=col(samples,'mem_used_mib');temp=col(samples,'temp_c')
 flags=[int(r['throttled_mask']) for r in samples if r['throttled_mask']]
 assert np.all((cpu>=0)&(cpu<=100))
 detail=[dict(mode=key,time_s=ts[i],cpu_pct=cpu[i-1],mem_mib=mem[i],temp_c=temp[i],cpu_mhz=samples[i]['cpu_mhz'],camera_delta=round(float(samples[i]['camera_frame'])-float(samples[i-1]['camera_frame'])) if samples[i]['camera_frame'] and samples[i-1]['camera_frame'] else None,detector_delta=round(float(samples[i]['model_count'])-float(samples[i-1]['model_count'])) if samples[i]['model_count'] and samples[i-1]['model_count'] else None) for i in range(1,len(samples))]
 result=dict(mode=key,duration_s=sec,cpu_total_pct=100*(1-delta(samples,'idle')/delta(samples,'ticks')),cpu_p95_pct=np.percentile(cpu,95),mem_mean_mib=mem.mean(),mem_peak_mib=mem.max(),temp_start_c=temp[0],temp_mean_c=temp.mean(),temp_peak_c=temp.max(),temp_end_c=temp[-1],throttle_or_mask=int(np.bitwise_or.reduce(flags)) if flags else None,camera_fps=rate(samples,'camera_frame','camera_stamp'),camera_unavailable_reads=sum(not r['camera_frame'] for r in samples) if key!='idle' else None,vision_error_samples=int(col(samples,'vision_error').sum()),camera_inactive_samples=int(sum(col(samples,'camera_live')==0)) if key!='idle' else None,model_inactive_samples=None,detector_fps=None,detector_outputs=None,timing_samples=None,timing_coverage_pct=None,mean_inference_ms=None,median_inference_ms=None,p95_inference_ms=None,p95_observed_age_ms=None,with_candidates_pct=None,frame_selection_pct=None,frame_gap_gt_1s=None)
 if key in ('person','face','record'):
  d=read(key+'_frames.csv');f=col(d,'model_count');seq=col(d,'source_frame');tt=col(d,'t_s')
  assert len(d)>2 and np.all(np.diff(f)>0) and np.all(np.diff(seq)>0)
  # First observation can be an inference that finished before the timed window.
  obs=d[1:];ms=col(obs,'inference_ms')
  outputs=int(f[-1]-f[0]);fps=outputs/(tt[-1]-tt[0])
  result.update(model_inactive_samples=int(sum(col(samples,'model_live')==0)),detector_fps=fps,detector_outputs=outputs,timing_samples=len(obs),timing_coverage_pct=100*len(obs)/outputs,mean_inference_ms=ms.mean(),median_inference_ms=np.median(ms),p95_inference_ms=np.percentile(ms,95),p95_observed_age_ms=np.percentile(col(obs,'observed_age_ms'),95),with_candidates_pct=100*(col(obs,'candidates')>0).mean(),frame_selection_pct=100*outputs/(seq[-1]-seq[0]),frame_gap_gt_1s=int(sum(np.diff(tt)>1)))
 return result,detail
allstats=[];details=[]
for key in labels:
 if not (raw/(key+'.csv')).exists():break
 row,ds=stats_for(key)
 allstats.append(row);details.extend(ds)
 print(key,' | '.join(f'{k}={float(v):.3f}' for k,v in row.items() if k!='mode' and v is not None))


assert len(allstats)==5
run=json.loads((raw/'run.json').read_text())
assert run['complete'] and all(p['label']==k for p,k in zip(run['phases'],labels)) and len(run['phases'])==5
assert run['after']['hardware']==run['initial'] and not run['after']['record_active'] and run['after']['control']=='free' and not run['after']['pending']
assert run['after']['vision']==run['initial_view']=='live' and run['after']['preview'] and run['after']['target']==run['initial_target']
assert not any(run['initial']['lamp_en']+run['initial']['cam_en']) and run['initial']['lift']==0
rec=read('recorder.csv')
points=[row for row in rec if row['row_type']=='sample']
assert any(row['event']=='recording_end' for row in rec)
for k in ('lamp_pan_enabled','lamp_tilt_enabled','camera_pan_enabled','camera_tilt_enabled','lift_direction'):
 assert all(row[k]=='0' for row in points),k
assert all(row['sync_mode']=='off' and row['vision_mode']=='detect' and row['target']=='person' for row in points)
seq=col(points,'frame_seq');seq=seq[np.isfinite(seq)]
saved=len(points);miss=int(max(col(rec,'missed_samples')));drops=int(max(col(rec,'dropped_events')))
record_hz=(saved-1)/delta(points,'elapsed_s')
raw_ids=set(int(i) for i in col(read('record_frames.csv'),'source_frame'))
rec_ids=set(int(i) for i in seq)
checks=dict(samples=saved,missed_samples=miss,dropped_events=drops,actual_hz=record_hz,duration_s=delta(points,'elapsed_s'),unique_detection_frames=len(rec_ids),matched_direct_ids=len(raw_ids&rec_ids),max_sample_gap_ms=1000*np.diff(col(points,'elapsed_s')).max(),camera_inactive=int((col(points,'camera_live')==0).sum()),detector_inactive=int((col(points,'detector_live')==0).sum()),still_checks=sum(p['checks'] for p in run['phases']),vision_error_samples=sum(d['vision_error_samples'] for d in allstats))
save('summary.csv',allstats);save('per_second.csv',details);save('recording_check.csv',[checks])
print('Recorder and monitoring',checks)
def value(v,digits=1):return '—' if v is None else f'{v:.{digits}f}'
idle,preview,person,face,record=allstats
peak=max(r['temp_peak_c'] for r in allstats)
mask=int(np.bitwise_or.reduce([r['throttle_or_mask'] for r in allstats if r['throttle_or_mask'] is not None]))
cpu_delta=record['cpu_total_pct']-person['cpu_total_pct']
fps_delta=100*(record['detector_fps']/person['detector_fps']-1)
duration=round(sum(d['duration_s'] for d in allstats))
def spark(series,bin_width=5):
 return [np.mean(series[i:i+bin_width]) for i in range(0,len(series),bin_width)]
print('Recording comparison',cpu_delta,fps_delta,'peak',peak,'mask',mask)

def chart(english):
 def tr(zh,eng):return eng if english else zh
 ink='#142f44';muted='#4e6575';teal='#007866';blue='#2356b5';amber='#9e5616';line='#d8e0e7'
 a=['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="790" viewBox="0 0 1200 790"><rect width="1200" height="790" fill="white"/><g font-family="Segoe UI, Microsoft YaHei, sans-serif">']
 def rect(x,y,w,h,c,r=0):a.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{c}" rx="{r}"/>')
 def txt(x,y,t,size=16,c=ink,w=400,anc='start'):a.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{w}" fill="{c}" text-anchor="{anc}">{t}</text>')
 def seg(x,y,u,v,c=line,w=1,dash='none'):a.append(f'<line x1="{x}" x2="{u}" y1="{y}" y2="{v}" stroke="{c}" stroke-width="{w}" stroke-dasharray="{dash}"/>')
 def dot(x,y,c,rad=5,white=False):a.append(f'<circle cx="{x}" cy="{y}" r="{rad}" fill="{("white" if white else c)}" stroke="{c if white else "white"}" stroke-width="2"/>')
 names=tr(zh,en)
 txt(42,38,tr('实验 G    /    树莓派 4B    •    5 种模式，每组 120 秒    /    2026-12-04','EXPERIMENT G     /     RASPBERRY PI 4B     •     5 MODES, 120 SECONDS EACH     /     2026-12-04'),15,teal,700)
 txt(42,85,tr('驾驶台运行负载与实时视觉性能','Console load and real-time vision performance'),33,ink,700)
 txt(42,119,tr('CPU 按整机四核总容量计算。相机帧率与检测输出分别计数，推理耗时取去重后的结果。','CPU is measured across all four cores. Camera and detector rates use separate counters. Repeated timings are excluded.'),17,muted)
 start=151;rowh=49
 rect(39,start,1122,42,'#eaf0f4',6)
 txt(55,178,tr('运行模式','Mode'),16,ink,600)
 txt(274,178,tr('平均 CPU','Mean CPU'),16,ink,600)
 for cx,l in [(555,tr('内存 MiB','RAM MiB')),(672,tr('峰温 °C','Max °C')),(799,tr('相机 FPS','Camera FPS')),(922,tr('检测 FPS','Detection FPS')),(1069,tr('推理均值 / P95 (ms)','Mean / p95 (ms)'))]:
  txt(cx,178,l,15,ink,600,'middle')
 for i,v in enumerate(allstats):
  y=start+42+rowh*i
  if i==4:rect(39,y,1122,rowh,'#edf8f5',4)
  seg(43,y+rowh,1158,y+rowh,line)
  txt(55,y+31,names[i],17,ink,600)
  rect(274,y+18,130,12,'#e0e6ed',4)
  rect(274,y+18,1.3*v['cpu_total_pct'],12,teal if i>=2 else '#6c8396',4)
  txt(475,y+31,value(v['cpu_total_pct'])+'%',17,ink,600,'end')
  for cx,k,dp in [(555,'mem_mean_mib',0),(672,'temp_peak_c',1),(799,'camera_fps',2),(922,'detector_fps',2)]:
   txt(cx,y+31,value(v[k],dp),17,teal if k=='detector_fps' and i>1 else ink,600 if k=='detector_fps' else 400,'middle')
  txt(1069,y+31,(value(v['mean_inference_ms'])+' / '+value(v['p95_inference_ms'])) if i>=2 else '—',17,ink,400,'middle')
 txt(44,483,tr('处理器温度随时间变化','Processor temperature over time'),21,ink,700)
 txt(1153,481,tr('各组按实测顺序排列，省略切换与预热时间','In run order, excluding mode switches and warm-up'),15,muted,400,'end')
 lo=5*math.floor((min(v['temp_start_c'] for v in allstats)-4)/5)
 hi=5*math.ceil((peak+2)/5);lo=min(lo,30)
 def yr(t):return 681-(t-lo)/(hi-lo)*161
 step=10 if hi-lo>=40 else 5
 for val in range(lo,hi+1,step):
  y=yr(val);seg(100,y,1148,y,line);txt(87,y+5,str(val)+'°',15,muted,400,'end')
 for i,k in enumerate(labels):
  x0=101+i*209.5
  if i:seg(x0,507,x0,683,'#b6c8d1',1,'4 4')
  rows=read(k+'.csv')
  pts=[(x0+4+j*201/120,float(r['temp_c'])) for j,r in enumerate(rows)]
  color=[muted,blue,teal,amber,teal][i]
  path=' '.join(f'{x:.1f},{yr(t):.1f}' for x,t in pts)
  a.append(f'<polyline points="{path}" fill="none" stroke="{color}" stroke-width="2.1" stroke-linejoin="round"/>')
  txt(x0+104,712,names[i],15,ink,600,'middle')
 seg(42,736,1158,736,line)
 txt(42,767,tr('每组只运行一次。推理耗时不含传输和显示，检测器只处理可用的最新帧。温度变化包含前面各组的累积影响。','One run per mode. Inference excludes streaming and display. The detector uses recent frames. Temperatures carry over between runs.'),15,muted)
 a.append('</g></svg>')
 return ''.join(a)
for lang in ['zh','en']:(out/f'performance_{lang}.svg').write_text(chart(lang=='en'),encoding='utf-8')


def multiline(rows):
 return ''.join('<tr>'+''.join('<td>'+escape(str(t))+'</td>' for t in row)+'</tr>' for row in rows)
table=multiline([[zh[i],value(r['duration_s'],2),value(r['cpu_total_pct'])+'%',value(r['cpu_p95_pct'])+'%',value(r['mem_mean_mib']),value(r['mem_peak_mib']),value(r['temp_start_c']),value(r['temp_end_c']),value(r['temp_peak_c'])] for i,r in enumerate(allstats)])
dtable=multiline([[zh[i],value(r['camera_fps'],2),value(r['detector_fps'],2),value(r['mean_inference_ms']),value(r['median_inference_ms']),value(r['p95_inference_ms']),str(r['timing_samples'])+' / '+str(r['detector_outputs']),value(r['with_candidates_pct'])+'%'] for i,r in enumerate(allstats) if i>=2])
buttons=''.join(f'<button type="button" onclick="pick({i})">{name}</button>' for i,name in enumerate(zh))
traces=[[{k:(round(float(v),3) if v is not None and k!='mode' else v) for k,v in d.items()} for d in details if d['mode']==label] for label in labels]
brief=f"""<p>树莓派 4B 在人体检测模式下每秒输出 <strong>{person['detector_fps']:.2f}</strong> 次检测结果，同时开启实验记录时为 <strong>{record['detector_fps']:.2f}</strong> 次。人脸检测为 <strong>{face['detector_fps']:.2f}</strong> 次。各组先等服务就绪并稳定至少 5 秒，再连续测量 120 秒。</p>
<p>开启记录时与单独人体检测相比，整机 CPU 平均占用相差 {cpu_delta:+.2f} 个百分点，检测输出频率相差 {fps_delta:+.2f}%。两组在不同时间各测一次，画面内容与温度可能变化，差值不能单独归因于记录器。</p>"""
proof=f"""<p><strong>实验记录。</strong> 最后一组生成 {saved:,} 条样本，按首末采样时间计算为 {record_hz:.2f} Hz。记录器报告漏采 {miss} 个周期，丢失 {drops} 条事件。最长采样间隔为 {checks['max_sample_gap_ms']:.1f} ms。CSV 中有 {len(rec_ids)} 个不同的检测帧号。记录器以约 10 Hz 保存状态，一帧可能写入多行。</p>
<p><strong>温度与供电。</strong> 5 组观测到的最高温度为 {peak:.1f}°C。每 5 秒查询一次系统状态，合并标志为 {hex(mask)}。{'采样中未见欠压或降频标志。' if mask==0 else '出现了系统状态标志，请结合原始记录分析。'} 各组依次测试，起始温度有差异。单组只有两分钟，不能据此推断长时间运行的温度上限。</p>
<p><strong>设备状态。</strong> 实测期间共检查 {checks['still_checks']:,} 次控制状态。灯头、相机云台输出保持关闭，推杆方向为零，底盘离线，没有轮速反馈。结束后已恢复人体目标选项和实时预览，关闭实验记录并释放控制。仅存性能与状态数字，无图像、音频或身份信息。</p>"""

html="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>实验 G · 树莓派 4B 实时计算性能</title>
<style>*{box-sizing:border-box}body{margin:0;background:#f3f6f7;color:#142f44;font:16px/1.7 "Segoe UI","Microsoft YaHei",sans-serif}main{max-width:1100px;margin:auto;padding:20px}section,header{background:white;border-radius:16px;padding:26px;margin:15px 0}h1,h2,h3{line-height:1.4;margin:0 0 14px}h1{font-size:30px}h2{font-size:22px}h3{font-size:18px}p{margin:8px 0}small,.muted{color:#526975}strong,.eyebrow{color:#007866}.eyebrow{font-weight:700;letter-spacing:1px}svg{width:100%;height:auto;display:block}button{font:inherit;font-size:14px;cursor:pointer;border:1px solid #c6d4db;border-radius:7px;background:white;color:#183649;padding:5px 10px;margin:3px}button[aria-pressed=true]{color:white;background:#007866;border-color:#007866}.wrap{overflow:auto}table{border-collapse:collapse;white-space:nowrap;font-variant-numeric:tabular-nums;width:100%;text-align:right}td,th{padding:7px 10px;border-bottom:1px solid #dfe7eb}td:first-child,th:first-child{text-align:left}th{background:#edf2f6}tr.flat{background:#fff3e1}#scene{position:relative;margin:14px auto 5px}img{display:block;width:100%}.box{position:absolute;left:40.712%;width:13.542%;height:8.642%;outline:2px solid #6affdc}.box b{position:absolute;right:104%;font-size:13px;color:#143448;background:#6affdc;top:0;padding:1px 6px}#stats{font-variant-numeric:tabular-nums}#title{margin-top:14px}@media(max-width:640px){main{padding:5px}section,header{padding:14px}h1{font-size:24px}.chart svg{min-width:780px}.box b{font-size:11px}}.readings{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:9px;margin-top:12px}.reading{padding:14px 12px;background:#edf4f6;border-radius:10px}.reading b{display:block;font-size:21px;line-height:1.5}input{width:100%;accent-color:#007866}.chart svg{min-width:950px}#bars{max-width:100%;height:150px;display:block}.note{background:#f2f6f8;padding:12px 16px;border-radius:8px}tr:last-child{background:#f1f8f6}</style>

<main><header><div class="eyebrow">移动照明机器人　/　实验 G　·　2026-12-04</div>
<h1>树莓派 4B 的实时视觉性能与记录开销</h1>BRIEF_TEXT</header>
<section><div class="wrap chart">FIGURE_HERE</div></section>
<section><h2>逐秒查看运行负载</h2><p>选择运行模式，拖动时间条查看采样值。图中每根柱表示一秒内的整机 CPU 占用，纵向范围为 0% 至 100%。</p>BUTTONS_HERE
<div id="readout" class="readings"></div><svg id="bars" viewBox="0 0 960 150" preserveAspectRatio="none" role="img" aria-label="每秒 CPU 占用曲线"></svg><input aria-label="查看时间" type="range" id="second" min="1" max="120" value="60" oninput="update()"><div style="display:flex;justify-content:space-between"><small>第 1 秒</small><small>第 120 秒</small></div>
<p class="muted">每秒相机输出与检测输出是相邻采样之间的计数差，采样时刻有轻微偏差。整段平均帧率见下表。</p></section>
<section><h2>视觉处理速度</h2><div class="wrap"><table><thead><tr><th>模式</th><th>相机 FPS</th><th>检测 FPS</th><th>均值 ms</th><th>中位 ms</th><th>P95 ms</th><th>计时数 / 输出数</th><th>有候选框占比</th></tr></thead><tbody>DETECT_TABLE</tbody></table></div>
<p>推理耗时取检测服务内部计时，人体检测有时还会运行姿态估计。计时不包括获取图像、画框、传输、浏览器显示或电机动作。P95 表示约 95% 的已采推理耗时不超过该值。</p>
<p>统计采用树莓派本机状态接口。按检测输出计数去重，去掉预热末尾已存在的第一条结果。相机 FPS 由预览输出计数和采集时间计算，检测 FPS 由检测累计计数与本机观测时刻计算。检测器选用最近的画面，未进入推理的画面不能直接计为相机丢帧。</p>
<p class="note">实验 G 没有标注人物，也没有要求固定站位。有候选框占比描述测试画面的处理负载，不能解释成识别准确率。全程未采集浏览器端视频延迟或底层相机硬件丢帧计数。</p></section>
<section><h2>整机资源与温度</h2><div class="wrap"><table><thead><tr><th>模式</th><th>时长 s</th><th>平均 CPU</th><th>CPU P95</th><th>内存均值 MiB</th><th>峰值 MiB</th><th>初温 °C</th><th>末温 °C</th><th>峰温 °C</th></tr></thead><tbody>RESOURCE_TABLE</tbody></table></div>
<p>以每秒采样的系统累计处理器时间计算整机占用，排除空闲与 I/O 等待，100% 表示全部四核。已用内存为系统总内存减可用内存。各组均包括操作系统、驾驶台和监测程序的开销。检测组另有约每 80 ms 一次的本机结果查询。</p>PROOF_TEXT</section></main>
<script>const t=TRACES_HERE;let mode=2;const el=id=>document.getElementById(id);function pick(i){mode=i;document.querySelectorAll('button').forEach((b,j)=>b.setAttribute('aria-pressed',String(i===j)));update()}
function update(){const n=+el('second').value;const v=t[mode][n-1];const vals=[['时间',n+' s'],['整机 CPU',v.cpu_pct.toFixed(1)+'%'],['内存',v.mem_mib.toFixed(0)+' MiB'],['温度',v.temp_c.toFixed(1)+' °C'],['相机输出',v.camera_delta??'—'],['检测输出',v.detector_delta??'—']];el('readout').innerHTML=vals.map(([k,v])=>'<div class="reading">'+k+'<b>'+v+'</b></div>').join('');el('bars').innerHTML=t[mode].map((v,j)=>'<rect x="'+(j*8)+'" y="'+(150-v.cpu_pct*1.46)+'" width="6.5" height="'+(v.cpu_pct*1.46)+'" fill="'+(j===n-1?'#c7630e':'#148574')+'"/>').join('')}pick(2)</script></html>"""
for pattern,replacement in [('BRIEF_TEXT',brief),('FIGURE_HERE',chart(False)),('BUTTONS_HERE',buttons),('DETECT_TABLE',dtable),('RESOURCE_TABLE',table),('PROOF_TEXT',proof),('TRACES_HERE',json.dumps(traces,separators=(',',':'),allow_nan=False))]:html=html.replace(pattern,replacement)
(out/'view.html').write_text(html,encoding='utf-8')

