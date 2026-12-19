from pathlib import Path
import csv,json,numpy as np
out=Path(__file__).resolve().parent if '__file__' in globals() and __file__!='<stdin>' else Path('outputs/experiment_D_20261204_lights_on')
def read(k):
 with (out/'raw'/(k+'.csv')).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def vals(rows,k):return np.array([float(r[k]) for r in rows if r[k]!=''])
def save(name,data):
 with (out/name).open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader()
  for r in data:w.writerow({k:round(float(v),6) if isinstance(v,(float,np.floating)) else v for k,v in r.items()})
def allboxes(r,m):return json.loads(r[m+'_candidates'])
def reliable(r,m):return [o for o in allboxes(r,m) if o[4]>=(.45 if m=='person' else .80)]
def cx(o):return (o[0]+o[2])/2
def cy(o):return (o[1]+o[3])/2
def summary(k,rows,m,which):
 group=[r for r in rows if which=='full' or 2<=float(r['t_s'])<12]
 n=len(group)
 cand=[allboxes(r,m) for r in group]
 valid=[reliable(r,m) for r in group]
 inzone=[[o for o in pp if 360<=cx(o)<=735] for pp in valid]
 best=[max(ob,key=lambda p:p[4]) for ob in inzone if ob]
 count=len(best)
 unique=sum(len(rr)==1 and len(z)==1 for rr,z in zip(valid,inzone))
 ms=vals(group,m+'_ms')
 return dict(condition=k,window=which,detector=m,n=n,any_raw=sum(bool(v) for v in cand),any_reliable=sum(bool(v) for v in valid),reliable_at_position=count,position_rate_pct=100*count/n,single_at_position=unique,single_rate_pct=100*unique/n,multiple_reliable=sum(len(v)>1 for v in valid),mean_score=np.mean([p[4] for p in best]) if best else None,sd_center_x_px=np.std([cx(p) for p in best],ddof=1) if count>1 else None,sd_center_y_px=np.std([cy(p) for p in best],ddof=1) if count>1 else None,mean_ms=ms.mean(),p95_ms=np.percentile(ms,95),mean_gray=vals(group,'room_gray').mean())

labels={'front':('正面站立','Front'),'side':('侧身站立','Profile'),'back':('背面站立','Back'),'seated':('正面坐姿','Seated'),'covered':('手遮下半脸','Lower face covered'),'empty':('空场对照','Empty scene')}
included=[k for k in labels if (out/'raw'/(k+'.csv')).exists()]
allrows={k:read(k) for k in included}
windows=['core','full']
metrics=[]
for k,rows in allrows.items():
 assert all(r['condition']==k and float(r['t_s'])>=0 for r in rows)
 assert min(np.diff(vals(rows,'capture_s')))>0 and min(np.diff(vals(rows,'seq')))>0
 for w in windows:
  for m in ['person','face']:metrics.append(summary(k,rows,m,w))
def res(k,m,w='core'):return next(x for x in metrics if x['condition']==k and x['detector']==m and x['window']==w)
def counts(k,w='core'):
 a,b=res(k,'person',w),res(k,'face',w)
 return [a['n'],a['reliable_at_position'],b['reliable_at_position'],a['single_at_position'],a['multiple_reliable']]
for k in included:print(k,counts(k),counts(k,'full'))
save('summary.csv',metrics)

poses=[k for k in included if k!='empty']
def core(k):return [r for r in allrows[k] if 2<=float(r['t_s'])<12]
n_core=sum(len(core(k)) for k in poses)
n_all=sum(len(allrows[k]) for k in poses)
tmean=[np.mean([float(r[m+'_ms']) for k in poses for r in core(k)]) for m in ('person','face')]
print(n_all,n_core,tmean)
for k in included:
 rows=core(k)
 extras=[p for r in rows for p in reliable(r,'person') if cx(p)>735]
 print(k,'extra right count',len(extras),'x min median max',np.round(np.percentile([cx(p) for p in extras],[0,50,100]),1) if extras else None)

assert all(k in included for k in ('front','side','back','seated','covered','empty'))
assert len(set(int(r['seq']) for k in included for r in read(k)))==sum(len(allrows[k]) for k in included)
def select_for_analysis(r,m):
 ok=reliable(r,m)
 here=[o for o in ok if 360<=cx(o)<=735]
 chosen=max(here,key=lambda p:p[4]) if here else None
 return len(ok),len(here),chosen
fr=[]
for k,rows in allrows.items():
 for r in rows:
  obs=dict(condition=k,frame=r['seq'],capture_s=float(r['capture_s']),time_s=float(r['t_s']),in_primary_window=int(2<=float(r['t_s'])<12))
  for m in ('person','face'):
   n,h,v=select_for_analysis(r,m)
   obs.update({m+'_above_threshold':n,m+'_at_position':h,m+'_only_target_at_position':int(n==1 and h==1),m+'_selected_score':v[4] if v else None,m+'_cx':cx(v) if v else None,m+'_cy':cy(v) if v else None,m+'_ms':r[m+'_ms']})
  fr.append(obs)
save('paired_frames.csv',fr)
for k in included:
 for m in ['person','face']:
  print(k,m,'full_any',res(k,m,'full')['any_reliable'],'core',res(k,m)['n'],'score',res(k,m)['mean_score'])
for rng in [(330,765),(395,700)]:
 assert all(sum(any(rng[0]<=cx(p)<=rng[1] for p in reliable(r,m)) for r in core(k))==res(k,m)['reliable_at_position'] for k in poses for m in ('person','face'))
def chart(en):
 def tr(zh,eng):return eng if en else zh
 ink='#142f44';muted='#4e6575';teal='#007866';blue='#2356b5';amber='#9e5616';line='#d8e0e7'
 a=['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="688" viewBox="0 0 1200 688"><rect width="1200" height="688" fill="white"/><g font-family="Segoe UI, Microsoft YaHei, sans-serif">']
 def rect(x,y,w,h,c,r=0):a.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{c}" rx="{r}"/>')
 def txt(x,y,t,size=16,c=ink,w=400,anc='start'):a.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{w}" fill="{c}" text-anchor="{anc}">{t}</text>')
 def seg(x,y,u,v,c=line,w=1,dash='none'):a.append(f'<line x1="{x}" x2="{u}" y1="{y}" y2="{v}" stroke="{c}" stroke-width="{w}" stroke-dasharray="{dash}"/>')
 def dot(x,y,c,rad=5,white=False):a.append(f'<circle cx="{x}" cy="{y}" r="{rad}" fill="{("white" if white else c)}" stroke="{c if white else "white"}" stroke-width="2"/>')
 txt(42,37,tr('实验 D    /    房间灯开启    •    5 个姿势    /    122 帧同画面对照    /    IMX708','EXPERIMENT D     /     ROOM LIGHTS ON     •     5 POSES     /     122 PAIRED FRAMES     /     IMX708'),15,teal,700)
 txt(42,82,tr('背面站立时，24 帧均检出人体，仅 4 帧满足单人条件','Back view: 24 body detections, only 4 single-target frames').replace('Back view:','Back view  ·'),32,ink,700)
 txt(42,117,tr('每个姿势取第 2 至第 12 秒。同一帧依次运行两种模型，统计站位内出现可信检测框的帧数。','Both detectors ran on the same frames from seconds 2–12. Bars show how often a box was detected at the test position.'),17,muted)
 for px,clr,lab in [(45,teal,tr('人体检测 · YOLOX-Nano','Body · YOLOX-Nano')),(358,blue,tr('人脸检测 · YuNet','Face · YuNet'))]:
  rect(px,147,20,13,clr,3);txt(px+28,160,lab,16,ink,600)
 txt(1003,160,tr('全画面仅一个可信人体框¹','Single body in frame¹'),16,ink,600,'middle')
 for v in (0,25,50,75,100):
  xx=218+4.7*v
  txt(xx,196,str(v)+'%',14,muted,400,'middle')
  seg(xx,206,xx,551,line)
 for i,k in enumerate(poses):
  y=216+69*i
  if i==2:rect(38,y-5,1124,65,'#fff4e5',8)
  txt(48,y+20,labels[k][int(en)],18,ink,600)
  txt(48,y+43,f"{len(core(k))} "+tr("帧","frames"),14,muted)
  for j,(m,clr) in enumerate([('person',teal),('face',blue)]):
   v=res(k,m);pct=v['position_rate_pct'];top=y+4+24*j
   rect(218,top,470,14,'#e5ebee',4)
   if pct:rect(218,top,pct*4.7,14,clr,4)
   txt(713,top+13,f"{v['reliable_at_position']}/{v['n']}  ({pct:.0f}%)",16,clr,600)
  q=res(k,'person')
  txt(1003,y+32,f"{q['single_at_position']}/{q['n']}  ({q['single_rate_pct']:.1f}%)",19,amber if i==2 else ink,700,'middle')
 seg(42,562,1158,562,line)
 txt(43,593,tr('¹ 单人条件要求全画面只有一个达到阈值的人体框，且位于受试者站位。这里只复核检测框，未启动跟随。','¹ The only qualifying body box must be at the test position. Tracking was disabled.'),16,ink,500)
 txt(43,625,tr('空场对照的 36 帧均未检出人体或人脸。背面组有 20 帧在画面右侧出现额外的人体框。','Neither detector fired in 36 empty-room frames. A second body box appeared on the right in 20 back-view frames.'),16,muted)
 txt(43,655,tr('样本来自同一人、同一机位、单次测试。检出比例不代表识别准确率，背面看不到脸属于预期情况。','One participant, one viewpoint, one run. Detection frequency is not accuracy. A face is not expected in a back view.'),15,muted)
 a.append('</g></svg>')
 return ''.join(a)
for lang in ['zh','en']:(out/f'detection_{lang}.svg').write_text(chart(lang=='en'),encoding='utf-8')

def cell(v,d=2):return f'{v:.{d}f}' if v is not None else '—'
def rows_html(data):return ''.join('<tr>'+''.join(f'<td>{v}</td>' for v in rr)+'</tr>' for rr in data)
def result_table(w):
 lines=[]
 for k in included:
  n,body,face,single,multi=counts(k,w)
  lines.append([labels[k][0],n,body,face,single,multi,cell(res(k,'person',w)['mean_score'],3),cell(res(k,'face',w)['mean_score'],3)])
 return rows_html(lines)
trace={}
for k in included:
 trace[k]=[dict(t=round(r['time_s'],2),body=r['person_at_position'],face=r['face_at_position'],total=r['person_above_threshold'],ok=r['in_primary_window']) for r in fr if r['condition']==k]
table=rows_html([[labels[k][0],('人体' if m=='person' else '人脸'),cell(v['mean_ms'],1),cell(v['p95_ms'],1),cell(v['sd_center_x_px']),cell(v['sd_center_y_px'])] for k in poses for m in ('person','face') for v in [res(k,m)]])
buttons=''.join(f'<button type="button" onclick="show({i})">{labels[k][0]}</button>' for i,k in enumerate(included))
html="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>实验 D · 开灯环境的人体与人脸检测</title>
<style>*{box-sizing:border-box}body{margin:0;background:#f3f6f7;color:#142f44;font:16px/1.7 "Segoe UI","Microsoft YaHei",sans-serif}main{max-width:1100px;margin:auto;padding:20px}section,header{background:white;border-radius:16px;padding:26px;margin:15px 0}h1,h2,h3{line-height:1.4;margin:0 0 14px}h1{font-size:30px}h2{font-size:22px}h3{font-size:18px}p{margin:8px 0}small,.muted{color:#526975}strong,.eyebrow{color:#007866}.eyebrow{font-weight:700;letter-spacing:1px}svg{width:100%;height:auto;display:block}button{font:inherit;font-size:14px;cursor:pointer;border:1px solid #c6d4db;border-radius:7px;background:white;color:#183649;padding:5px 10px;margin:3px}button[aria-pressed=true]{color:white;background:#007866;border-color:#007866}.wrap{overflow:auto}table{border-collapse:collapse;white-space:nowrap;font-variant-numeric:tabular-nums;width:100%;text-align:right}td,th{padding:7px 10px;border-bottom:1px solid #dfe7eb}td:first-child,th:first-child{text-align:left}th{background:#edf2f6}tr.flat{background:#fff3e1}#scene{position:relative;margin:14px auto 5px}img{display:block;width:100%}.box{position:absolute;left:40.712%;width:13.542%;height:8.642%;outline:2px solid #6affdc}.box b{position:absolute;right:104%;font-size:13px;color:#143448;background:#6affdc;top:0;padding:1px 6px}#stats{font-variant-numeric:tabular-nums}#title{margin-top:14px}@media(max-width:640px){main{padding:5px}section,header{padding:14px}h1{font-size:24px}.chart svg{min-width:780px}.box b{font-size:11px}}.readings{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:9px;margin-top:12px}.reading{padding:14px 12px;background:#edf4f6;border-radius:10px}.reading b{display:block;font-size:21px;line-height:1.5}input{width:100%;accent-color:#007866}.chart svg{min-width:950px}#bars{max-width:100%;height:150px;display:block}.note{background:#f2f6f8;padding:12px 16px;border-radius:8px}tr:last-child{background:#f1f8f6}</style>
<main><header><div class="eyebrow">移动照明机器人　/　实验 D · 房间灯开启　/　2026-12-04</div><h1>哪个姿势最容易让驾驶台失去单人目标？</h1>
<p>背面站立时，人体模型能找到站位上的人，但画面右侧频繁多出一个人体框。24 帧中只有 4 帧满足驾驶台的单人筛选条件。该现象值得在移动跟随前复核。</p>
<p>固定机位，五个姿势各约 15 秒，共 185 帧。另取空场对照 36 帧。树莓派在同一张预览图上交替先后运行 YOLOX-Nano 和 YuNet，仅记录数字，不保存影像。实验未接管驾驶台，也未启动车轮、推杆、云台、灯光联动或跟随。</p></header>
<section><div class="wrap chart">FIGURE_HERE</div>
<h2>为什么同时统计检出和单人条件</h2>
<p>在 1152 × 648 的画面中，根据正面组和站位约定，用框中心横坐标 360 至 735 像素作为受试者所在范围。采用驾驶台筛选阈值，人体分数至少 0.45，人脸至少 0.80。站位有框就计为检出。若画面其他位置同时有第二个达到阈值的人体框，驾驶台会等待单一目标。把站位范围分别改为 330–765 和 395–700 像素，五组主要检出数均不变。</p>
<p>单人条件只复核数量和分数，不包含驾驶台的画面时效、连续确认等条件，也不代表实际跟随成功率。背面组多出的 20 个框中心横坐标在 847 至 899 像素之间，空场没有重现。没有逐帧人工标注，无法确定多框出现的原因。</p>
<h2>对照时间段</h2><p>背面组的 4 个人脸框都出现在第 12.86 至 14.08 秒，框中心迅速向画面左上方移动。为减少换姿势的影响，查看数据后统一选用第 2 至第 12 秒，主分析共 122 帧。可以切换到完整时段核对这一选择的影响。</p>
<select id="window" style="font:inherit;padding:7px" onchange="switchTable()"><option value="core">第 2 到第 12 秒</option><option value="full">完整时段</option></select>
<div class="wrap"><table><thead><tr><th>场景</th><th>帧数</th><th>站位人体</th><th>站位人脸</th><th>单一人体</th><th>多人体框</th><th>人体均分</th><th>人脸均分</th></tr></thead><tbody id="summary"></tbody></table></div>
<p class="muted">均分只用站位内达到阈值的框计算，同帧多个框取最高分。分数高低不能直接跨模型比较。</p></section>
<section><h2>每一帧检出了什么</h2>BUTTONS_HERE<div class="wrap"><svg id="trace" viewBox="0 0 960 225" style="min-width:750px" role="img" aria-label="人体、人脸与多人体框的逐帧检出时间图"></svg></div><p id="stat"></p>
<p class="muted">色块表示该帧满足左侧条件，灰块表示未满足。两端淡色区域不计入主分析。空场按整幅画面另查，36 帧均未出现任何候选框。</p></section>
<section><h2>检测耗时与框中心波动</h2><div class="wrap"><table><thead><tr><th>姿势</th><th>模型</th><th>平均耗时 ms</th><th>P95 ms</th><th>水平标准差 px</th><th>垂直标准差 px</th></tr></thead><tbody>LATENCY_HERE</tbody></table></div>
<p>统计第 2 至第 12 秒内的模型调用时间。两模型串行处理同一批图像，每帧交换调用顺序，不含姿态模型、网络传输和画面显示。框中心波动同时受人体自然动作、取景和模型影响。实验 G 测量驾驶台实际运行负载，两组耗时的测量范围不同。</p>
<p>本次遮挡为坐姿、手遮下半张脸、眼睛露出。它和未遮挡坐姿都在 24 帧中检出了人脸。侧身时检出 12/25 帧，背面没有可见正脸。结果适用于本次取景和动作，不能解释成身份识别率、通用遮挡性能或模型准确率。</p></section></main>
<script>const data=TRACES_HERE,tables=TABLE_HERE;function switchTable(){document.getElementById('summary').innerHTML=tables[document.getElementById('window').value]}switchTable();
function show(i){const v=Object.values(data)[i];document.querySelectorAll('button').forEach((b,j)=>b.setAttribute('aria-pressed',String(i===j)));const tx=(x,y,t)=>'<text font-size="16" fill="#142f44" x="'+x+'" y="'+y+'">'+t+'</text>';let pic='';[['站位人体','#007866'],['站位人脸','#2356b5'],['多个人体框','#b3610d']].forEach(([l,c],j)=>{pic+=tx(10,53+j*53,l);v.forEach((r,k)=>{let hit=[r.body,r.face,r.total>1][j];pic+='<rect x="'+(133+r.t*52)+'" y="'+(30+j*53)+'" width="16" height="30" rx="2" fill="'+(hit?c:'#dce4e9')+'" opacity="'+(r.ok?1:.38)+'"><title>'+r.t+' s</title></rect>'})});for(let t=0;t<=15;t+=3)pic+=tx(133+t*52,203,t+' s');document.getElementById('trace').innerHTML=pic;document.getElementById('stat').textContent='完整时段共 '+v.length+' 帧，站位检出人体 '+v.filter(r=>r.body).length+' 帧，人脸 '+v.filter(r=>r.face).length+' 帧。'}show(2)</script></html>"""
for pat,val in [('FIGURE_HERE',chart(False)),('BUTTONS_HERE',buttons),('TRACES_HERE',json.dumps(trace)),('TABLE_HERE',json.dumps({w:result_table(w) for w in windows},ensure_ascii=False)),('LATENCY_HERE',table)]:html=html.replace(pat,val)
(out/'view.html').write_text(html,encoding='utf8')

