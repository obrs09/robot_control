from pathlib import Path
import hashlib, json, csv, base64
import numpy as np
from PIL import Image
out=Path(__file__).resolve().parent if '__file__' in globals() and __file__!='<stdin>' else Path('outputs/static_lamp_20261204/experiment_A')
out.mkdir(parents=True,exist_ok=True)
root=out.parent
def meta(p):return json.loads((p/'capture.json').read_text(encoding='utf-8-sig'))
def read(p,f):
 path=p/f['name']
 assert hashlib.sha256(path.read_bytes()).hexdigest()==f['sha256']
 with Image.open(path) as im:
  assert im.size==(1152,648)
  return np.array(im.convert('L'))
def band(a,y):return a[...,y:y+56,469:625].mean(axis=(-2,-1))
def bands(a):return np.stack([band(a,y) for y in (229,375,485)],axis=-1)
def profile(a):return np.concatenate([a[...,205:555,467:492],a[...,205:555,578:623]],axis=-1).mean(-1)
bg=root/'background_02'
assert len(meta(bg)['frames'])==15
dark=np.median([read(bg,f) for f in meta(bg)['frames']],axis=0)
print('dark',bands(dark))
extra=[];groups=[];mapping=[];tele=[];photos=[]
for n in (1,2):
 d=root/f'tilt_sweep_{n:02d}'
 m=meta(d);assert m['complete'] and m['after']['control']=='free' and not m['after']['tilt_enabled']
 with (d/'telemetry.csv').open(encoding='utf-8-sig') as fp:rows=list(csv.DictReader(fp))
 ss=[r for r in rows if r['row_type']=='sample']
 markers=[r for r in rows if r['event']=='marker']
 assert len(markers)==len(m['stages'])
 for k in ('camera_pan_enabled','camera_tilt_enabled','lamp_pan_enabled','lift_direction','missed_samples','dropped_events','base_online'):
  assert all(r[k]=='0' for r in ss)
 assert all(r[k]=='' for r in ss for k in ('wheel_cmd_left_mm_s','wheel_cmd_right_mm_s'))
 tele.append(dict(run=n,samples=len(ss),markers=len(markers),missed=0,dropped=0,camera_pan_enabled=0,camera_tilt_enabled=0,lamp_pan_enabled=0,lift_direction=0,base_online=0,wheel_feedback='unavailable',control_end=m['after']['control'],tilt_enabled_end=m['after']['tilt_enabled'],tilt_end_deg=m['after']['tilt']))
 ts=np.array([float(r['monotonic_s']) for r in ss])
 frames=[f for st in m['stages'] for f in st['frames']]
 assert len(set(f['frame'] for f in frames))==len(frames) and all(x['capture_s']<y['capture_s'] for x,y in zip(frames,frames[1:]))
 assert [st['cmd_deg'] for st in m['stages']]==([0,-5,-10,-15,-20,-25,-30,-15,0] if n==1 else [0,5,10,15,20,25,30])
 for st in m['stages']:
  idx=st['index'];cmd=st['cmd_deg']; angle=30-cmd
  assert len(st['frames'])==10
  imgs=np.stack([read(d,f) for f in st['frames']])
  I=np.median(imgs,axis=0);delta=I-dark
  b=bands(delta); pr=profile(delta); per=bands(imgs)-bands(dark)
  ratios=per[:,2]/per[:,0]
  yy,xx=np.nonzero(I[290:378,496:577]<65)
  bounds=[int(xx.min()+496),int(yy.min()+290),int(xx.max()+496),int(yy.max()+290)] if len(xx) else []
  sat=np.concatenate([imgs[:,y:y+56,469:625] for y in (229,375,485)],axis=1)
  side=np.concatenate([delta[:,467:492],delta[:,578:623]],axis=1)
  g=dict(run=n,stage=idx,phase='return' if idx>7 else ('up' if n==1 else 'down'),cmd_deg=cmd,old_nominal_elevation_deg=angle,original_label_deg=st['beam_est_deg'],frames=len(imgs),upper=b[0],middle=b[1],lower=b[2],lower_over_upper=b[2]/b[0],ratio_min=ratios.min(),ratio_max=ratios.max(),three_band_spread_pct=np.ptp(b)/np.mean(b)*100,raw_ratio=band(I,485)/band(I,229),side_ratio=side[485:541].mean()/side[229:285].mean(),local_centroid_y_px=np.average(np.arange(205,555),weights=np.maximum(pr,0)),focus_before=st['focus_before']['position'],focus_after=st['focus_after']['position'],bright_pixels_pct=100*(sat>=250).mean(),foam_bbox_px=' '.join(map(str,bounds)))
  extra.append(dict(ceiling_bed=delta[410:590,777:967].mean()/delta[25:135,430:680].mean(),curtain2=delta[380:515,450:625].mean()/delta[190:260,445:685].mean(),left_only=delta[485:541,469:492].mean()/delta[229:285,469:492].mean(),right_only=delta[485:541,578:623].mean()/delta[229:285,578:623].mean()))
  groups.append(g);photos.append(d/st['frames'][4]['name'])

  for f,br in zip(st['frames'],per):
   j=int(abs(ts-f['capture_s']).argmin()); td=abs(ts[j]-f['capture_s'])
   assert td<0.15 and float(ss[j]['lamp_tilt_cmd_deg'])==cmd,(n,idx,td,ss[j]['lamp_tilt_cmd_deg'])
   mapping.append(dict(run=n,stage=idx,phase=g['phase'],filename=d.name+'/'+f['name'],frame=f['frame'],capture_s=f['capture_s'],telemetry_offset_ms=td*1000,cmd_deg=cmd,old_nominal_elevation_deg=angle,upper=br[0],middle=br[1],lower=br[2],lower_over_upper=br[2]/br[0]))
print(len(mapping),max(f['telemetry_offset_ms'] for f in mapping))

def fit(x,values):
 x=np.array(x,dtype=float); y=np.array(values,dtype=float)
 grid=np.arange(5.,25.001,.01)
 z=np.minimum(x[None,:],grid[:,None])
 u=z-z.mean(axis=1,keepdims=True)
 slope=u@(y-y.mean())/np.sum(u*u,axis=1)
 pred=y.mean()+slope[:,None]*u
 sse=((y-pred)**2).sum(axis=1)
 j=sse.argmin()
 return dict(knee_deg=grid[j],slope=slope[j],intercept=y.mean()-slope[j]*z[j].mean(),r2=1-sse[j]/np.sum((y-y.mean())**2),rmse=(sse[j]/len(y))**.5)
def analyse():
 rows=[{**g,**e} for g,e in zip(groups,extra) if g['run']==2]
 x=[g['cmd_deg'] for g in rows]
 stats=[]
 for k in ('lower_over_upper','raw_ratio','side_ratio','local_centroid_y_px','curtain2','left_only','right_only','ceiling_bed'):
  y=[g[k] for g in rows]
  res=fit(x,y)
  stats.append(dict(metric=k,**res))
  print(k,*(round(a,5) for a in res.values()),'span',round(np.ptp(y[3:]),5),'steps',np.round(np.diff(y),4))
 return stats
fits=analyse()

def save(name,rows):
 with (out/name).open('w',encoding='utf-8-sig',newline='') as fp:
  w=csv.DictWriter(fp,fieldnames=list(rows[0]))
  w.writeheader()
  for row in rows:w.writerow({k:round(float(v),6) if isinstance(v,(np.floating,float)) else v for k,v in row.items()})
knee=fits[0]['knee_deg']
home=int(round(knee/5)*5)
assert home==15
for r in groups+mapping:
 c=r['cmd_deg']
 r['assumed_elevation_deg']=max(0,home-c)
 r['optical_response']='plateau' if c>home else ('transition' if c==home else 'responsive')
for g,ex in zip(groups,extra):g.update(ex)
save('stages.csv',groups);save('frames.csv',mapping);save('fit.csv',fits);save('telemetry_checks.csv',tele)
summary=[]
for a in range(0,46,5):
 selected=[r for r in groups if r['phase']!='return' and r['cmd_deg']==home-a]
 assert len(selected)==(2 if a==15 else 1)
 metrics={key:np.mean([g[key] for g in selected]) for key in ('lower_over_upper','local_centroid_y_px','three_band_spread_pct')}
 summary.append(dict(assumed_elevation_deg=a,cmd_deg=home-a,n_groups=len(selected),frames=10*len(selected),**metrics))
save('response.csv',summary)
print('fit threshold',knee,'home',home,'crossing',20+5*(summary[4]['lower_over_upper']-1)/(summary[4]['lower_over_upper']-summary[5]['lower_over_upper']))
initial=np.array([groups[0][k] for k in ['upper','middle','lower']])
second=np.array([groups[9][k] for k in ['upper','middle','lower']])
print('home diff',100*(second.mean()/initial.mean()-1),'ratio diff',100*(groups[9]['lower_over_upper']/groups[0]['lower_over_upper']-1))
print('step means',np.diff([g['lower_over_upper'] for g in groups[9:]]).reshape(2,3).__abs__().mean(axis=1))
def chart(en):
 def tr(zh,eng):return eng if en else zh
 ink='#142f44';muted='#4e6575';teal='#007866';blue='#2356b5';amber='#9e5616';line='#d8e0e7'
 a=['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="688" viewBox="0 0 1200 688"><rect width="1200" height="688" fill="white"/><g font-family="Segoe UI, Microsoft YaHei, sans-serif">']
 def rect(x,y,w,h,c,r=0):a.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{c}" rx="{r}"/>')
 def txt(x,y,t,size=16,c=ink,w=400,anc='start'):a.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{w}" fill="{c}" text-anchor="{anc}">{t}</text>')
 def seg(x,y,u,v,c=line,w=1,dash='none'):a.append(f'<line x1="{x}" x2="{u}" y1="{y}" y2="{v}" stroke="{c}" stroke-width="{w}" stroke-dasharray="{dash}"/>')
 def dot(x,y,c,rad=5,white=False):a.append(f'<circle cx="{x}" cy="{y}" r="{rad}" fill="{("white" if white else c)}" stroke="{c if white else "white"}" stroke-width="2"/>')
 def X(c):return 94+(c+30)*12.3
 def Y(r):return 499-(r-.8)*788
 txt(44,40,tr('实验 A    /    静态照明      •      约 2.4 m      /      16 组，共 160 帧','EXPERIMENT A     /     STATIC LIGHTING      •      ~2.4 m     /     16 SETS, 160 FRAMES'),15,teal,700)
 txt(44,85,tr('从回中向下调约 15° 后，帘子上的光分布趋于稳定','The light distribution levels off near a +15° tilt command'),32,ink,700)
 txt(44,121,tr('横轴采用舵机指令，正值向下。纵轴为扣除关灯背景后，帘子下部与上部的平均灰度之比。','Positive commands tilt down. The ratio compares lower and upper curtain patches after background subtraction.'),18,muted)
 rect(X(15),Y(1.2),X(30)-X(15),499-Y(1.2),'#fcf0df')
 for i in range(9):
  v=.8+.05*i
  seg(X(-30),Y(v),X(30),Y(v),'#748691' if i==4 else line,1.4 if i==4 else 1,'5 4' if i==4 else 'none')
  txt(78,Y(v)+5,f'{v:.2f}',15,muted,400,'end')
 for c in range(-30,31,5):
  seg(X(c),499,X(c),505,muted)
  txt(X(c),527,str(c) if c<=0 else '+'+str(c),15,ink,700 if c in (0,15) else 400,'middle')
 seg(X(0),Y(1.2),X(0),499,'#8b9ca9',1,'4 4')
 seg(X(knee),Y(1.2),X(knee),499,amber,1.6,'5 4')
 txt(94,165,tr('下部 / 上部','Lower / upper'),16,ink,600)
 txt(X(22.6),406,tr('变化很小','Plateau'),17,amber,700,'middle')
 txt(X(22.6),432,tr('+15° 至 +30°','+15° to +30°'),15,amber,400,'middle')
 txt(X(-19),307,tr('上下等亮','Equal brightness'),15,muted)
 txt(X(0),560,tr('相对回中的俯仰指令（°）','Tilt command relative to home (°)'),17,ink,600,'middle')
 for subset,clr in [(groups[:7],blue),(groups[9:],teal)]:
  pts=[(X(g['cmd_deg']),Y(g['lower_over_upper'])) for g in subset]
  for (x,y),(u,v) in zip(pts,pts[1:]):seg(x,y,u,v,clr,3.2)
  for x,y in pts:dot(x,y,clr,6)
 for g in groups[7:9]:dot(X(g['cmd_deg']),Y(g['lower_over_upper']),ink,8,True)
 for px,clr,title,ring in [(100,blue,tr('第一轮 · 上调','Run 1 · up'),False),(321,teal,tr('第二轮 · 下调','Run 2 · down'),False),(559,ink,tr('第一轮 · 回程复测','Run 1 · return'),True)]:
  dot(px,600,clr,6,ring);txt(px+16,606,title,16,ink,500)
 rect(873,159,289,449,'#f1f5f7',14)
 txt(895,195,tr('光分布转折点','Optical breakpoint'),17,muted,600)
 txt(895,244,'+15.3°',38,teal,700)
 txt(895,274,tr('按亮度重心复核为 +15.2°','Centroid check  +15.2°'),16,ink)
 seg(896,298,1138,298,line)
 txt(895,331,tr('回中仰角粗估','Estimated home elevation'),17,muted,600)
 txt(895,378,'≈ 15°',38,ink,700)
 txt(895,409,tr('假设末端接近水平，且有效段','Assumes a level endpoint'),16,ink)
 txt(895,433,tr('每 1° 指令约转动 1°。','and 1° of travel per 1° input.'),16,ink)
 seg(896,457,1138,457,line)
 txt(895,490,tr('上下等亮区间','Equal-brightness bracket'),17,muted,600)
 txt(895,536,'20° – 25°',32,blue,700)
 txt(895,570,tr('按上述假设换算的仰角','Under the same assumptions'),16,ink)
 seg(44,633,1156,633,line)
 txt(44,665,tr('角度来自指令与目测水平参考。亮度比反映选区的相对变化，无法直接给出光轴角度或照度。','Angles use a visual level reference. The ratio measures relative image brightness, not beam direction or illuminance.'),16,muted)
 a.append('</g></svg>')
 return ''.join(a)
for lang in ['zh','en']:(out/f'distribution_{lang}.svg').write_text(chart(lang=='en'),encoding='utf-8')

def phase(g):return {'up':'上调','down':'下调','return':'回程'}[g['phase']]
def deg(c):return ('+' if c>0 else '')+str(c)+'°'
def estimated(g):return ('≈0° · 平台' if g['cmd_deg']>15 else '≈'+str(g['assumed_elevation_deg'])+'°')
table=''.join(f"""<tr class="{'flat' if g['cmd_deg']>15 else ''}"><td>{g['run']} · {phase(g)}</td><td>{deg(g['cmd_deg'])}</td><td>{estimated(g)}</td><td>{g['upper']:.1f}</td><td>{g['middle']:.1f}</td><td>{g['lower']:.1f}</td><td>{g['lower_over_upper']:.4f}</td><td>{g['local_centroid_y_px']:.2f}</td></tr>""" for g in groups)
pics=[dict(title=f"第{g['run']}轮 · {phase(g)} · 指令 {deg(g['cmd_deg'])} · 暂估仰角 {estimated(g)}",stats=f"上 {g['upper']:.1f}　中 {g['middle']:.1f}　下 {g['lower']:.1f}　下 / 上 {g['lower_over_upper']:.4f}",src=base64.b64encode(p.read_bytes()).decode()) for g,p in zip(groups,photos)]
buttons=''.join(f'<button type="button" onclick="show({i})">{phase(g)} {deg(g["cmd_deg"])}</button>' for i,g in enumerate(groups))
html="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>实验 A · 灯头俯仰与帘面亮度</title>
<style>*{box-sizing:border-box}body{margin:0;background:#f3f6f7;color:#142f44;font:16px/1.7 "Segoe UI","Microsoft YaHei",sans-serif}main{max-width:1100px;margin:auto;padding:20px}section,header{background:white;border-radius:16px;padding:26px;margin:15px 0}h1,h2,h3{line-height:1.4;margin:0 0 14px}h1{font-size:30px}h2{font-size:22px}h3{font-size:18px}p{margin:8px 0}small,.muted{color:#526975}strong,.eyebrow{color:#007866}.eyebrow{font-weight:700;letter-spacing:1px}svg{width:100%;height:auto;display:block}button{font:inherit;font-size:14px;cursor:pointer;border:1px solid #c6d4db;border-radius:7px;background:white;color:#183649;padding:5px 10px;margin:3px}button[aria-pressed=true]{color:white;background:#007866;border-color:#007866}.wrap{overflow:auto}table{border-collapse:collapse;white-space:nowrap;font-variant-numeric:tabular-nums;width:100%;text-align:right}td,th{padding:7px 10px;border-bottom:1px solid #dfe7eb}td:first-child,th:first-child{text-align:left}th{background:#edf2f6}tr.flat{background:#fff3e1}#scene{position:relative;margin:14px auto 5px}img{display:block;width:100%}.box{position:absolute;left:40.712%;width:13.542%;height:8.642%;outline:2px solid #6affdc}.box b{position:absolute;right:104%;font-size:13px;color:#143448;background:#6affdc;top:0;padding:1px 6px}#stats{font-variant-numeric:tabular-nums}#title{margin-top:14px}@media(max-width:640px){main{padding:5px}section,header{padding:14px}h1{font-size:24px}.chart svg{min-width:780px}.box b{font-size:11px}}</style>
<main><header><div class="eyebrow">移动照明机器人　/　实验 A　·　2026-12-04</div>
<h1>回中仰角粗估为 15°，向下调节的后半段变化很小</h1>
<p>灯带横放，长约 25 cm，距帘子约 2.4 m。两轮共 16 组，每组 10 帧，另有 15 帧关灯背景。两轮都只改变了灯头俯仰指令。</p>
<p><strong>观测到的转折点位于向下 +15.3° 的指令附近。</strong> 若末端如现场目测接近水平，且有效行程内每 1° 指令对应约 1° 实际转动，回中约为上仰 15°。如末端仍上仰 5°，按相同比例回中就约为 20°。本次没有测到绝对水平或舵机实际转角。</p></header>
<section><div class="wrap chart">CHART_HERE</div>
<h2>两轮合并后能看出什么</h2>
<p><strong>向下调节。</strong> 指令从 0° 增至 +15° 时，下部与上部的亮度比由 1.0489 升至 1.1554。再到 +20°、+25°、+30° 时，分别为 1.1593、1.1559、1.1533。前后三步每步平均绝对变化分别为 0.0355 和 0.0033，后段减小约 91%。同一段内局部亮度重心的上下波动范围只有 0.19 像素。现有记录不能区分机械限位、舵机响应和宽光束的影响。</p>
<p><strong>向上调节。</strong> 第一轮从回中向上调 30° 指令，亮度比由 1.0460 降到 0.8408。按新假设，仰角范围约为 15° 至 45°。指令 −5° 与 −10° 两档的比值分别为 1.0168、0.9825，分别对应约 20°、25° 仰角。线性插值得到上下选区等亮处约为指令 −7.4°，即暂估仰角 22° 左右。中部仍略亮，等亮点仅适用于这块帘子和当前机位。</p>
<p><strong>重复性。</strong> 第一轮起点、第一轮回程和第二轮起点的回中亮度比分别为 1.0460、1.0450 和 1.0489。两轮起点的三块区域平均灰度增量相差 4.1%，比值相差 0.28%。第一轮指令 −15° 去、回程的比值为 0.9515 和 0.9438。两轮按相同指令对齐，主要比较比值。</p></section>
<section><h2>逐档查看原图</h2><p class="muted">点选指令查看该组第 5 帧。三个框标明计算区域，下面的数字取自整组 10 帧。</p>
<div>BUTTONS_HERE</div><h3 id="title"></h3><div id="scene"><img id="photo" alt="实验现场帘面与灯光"><div class="box" style="top:35.34%"><b>上</b></div><div class="box" style="top:57.87%"><b>中</b></div><div class="box" style="top:74.85%"><b>下</b></div></div><div id="stats"></div></section>
<section><h2>各档结果</h2><p>正指令向下，负指令向上。仰角列按回中 15°、平台近水平换算。浅色三行保留作平台检查，合并时不再当作三个不同仰角。</p>
<div class="wrap"><table><thead><tr><th>轮次与方向</th><th>指令</th><th>仰角估计</th><th>上</th><th>中</th><th>下</th><th>下 / 上</th><th>重心 y (px)</th></tr></thead><tbody>ROWS_HERE</tbody></table></div></section>
<section><h2>计算与复核</h2>
<p>图像尺寸为 1152 × 648。每组取逐像素灰度中位数，减去更换吸音棉后的 15 张关灯背景中位数。选区横坐标为 [469,625)，纵坐标分别为 [229,285)、[375,431)、[485,541)。三个区域均避开黑色吸音棉和胶带。灰度来自 8 位 JPEG，数值受相机处理、对焦和帘子褶皱影响，不能换算为勒克斯。</p>
<p>记向下指令为 c，以第二轮七档数据最小二乘拟合 R = a + b × min(c, k)。R 为下部与上部的平均灰度增量之比，拟合得到 a = 1.0492，b = 0.00697，k = 15.34°，R² = 0.997。用两侧白帘的正灰度增量作权重，在 y ∈ [205,555) 内计算局部重心，转折为 15.20°。左右分别取样得到 15.00° 和 15.37°。这些计算共用同一批照片，5° 采样步距无法支持小数位的物理角度精度。</p>
<p>第一轮记录使用了旧方向，原文件名中的仰角不再用于合并。所有组以原始俯仰指令为准，暂按仰角 ≈ max(0°, 15° − c) 重标。主曲线只取 −30° 至 +15° 的 10 个指令档，两轮起始回中的比值取平均，两次回程只作复核。第二轮 +20° 至 +30° 的原始记录仍完整保留。若要确认绝对角度，可在下次断电静止时把手机水平仪贴在与灯条出光轴平行的直边上，分别读回中和近水平两处，注意灯板平面与出光轴相差 90°。</p>
<p>已逐张核对图像校验值和时间。160 张亮灯图与最近设备记录的时间差均小于 50 ms，且指令一致。两轮合计 1,059 个采样点无漏采，相机云台双轴和灯头水平轴均未使能，推杆方向始终为零。底盘离线，轮速无反馈。第二轮结束时俯仰指令为 +30°，输出已释放。没有改动实机回中标定。</p></section></main>
<script>const pics=PICTURES_HERE;function show(i){let p=pics[i];document.getElementById('title').textContent=p.title;document.getElementById('photo').src='data:image/jpeg;base64,'+p.src;document.getElementById('stats').textContent=p.stats;document.querySelectorAll('button').forEach((b,k)=>b.setAttribute('aria-pressed',k===i?'true':'false'))}show(9)</script></html>"""
(out/'view.html').write_text(html.replace('BUTTONS_HERE',buttons).replace('ROWS_HERE',table).replace('CHART_HERE',chart(False)).replace('PICTURES_HERE',json.dumps(pics,ensure_ascii=False)),encoding='utf-8')

