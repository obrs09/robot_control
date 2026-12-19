from pathlib import Path
from PIL import Image
import numpy as np
import hashlib,json,csv,base64
out=Path(__file__).resolve().parent if '__file__' in globals() and __file__!='<stdin>' else Path('outputs/static_lamp_20261204/experiment_B')
d=out/'raw_02'
bg=out.parent/'background_02'
def meta(p):return json.loads((p/'capture.json').read_text(encoding='utf-8-sig'))
def read(p,f):
 path=p/f['name']
 assert hashlib.sha256(path.read_bytes()).hexdigest()==f['sha256']
 with Image.open(path) as im:
  assert im.size==(1152,648)
  return np.array(im.convert('L'))
m=meta(d)
print('final',m['complete'],m['after'])
assert m['complete'] and m['after']['control']=='free' and m['after']['position']==[0,0] and not any(m['after']['enabled']) and not m['after']['pending'] and m['fixed_devices']==m['after']['static']
with (d/'telemetry.csv').open(encoding='utf-8-sig') as fp:rows=list(csv.DictReader(fp))
ss=[r for r in rows if r['row_type']=='sample']
markers=[r for r in rows if r['event']=='marker']
assert len(markers)==len(m['stages'])==10
for k in ('camera_pan_enabled','camera_tilt_enabled','lift_direction','missed_samples','dropped_events','base_online'):
 assert all(r[k]=='0' for r in ss),k
assert all(r[k]=='' for r in ss for k in ('wheel_cmd_left_mm_s','wheel_cmd_right_mm_s'))
ts=np.array([float(r['monotonic_s']) for r in ss])
frames=[f for st in m['stages'] for f in st['frames']]
assert len(set(f['frame'] for f in frames))==len(frames)==100 and all(x['capture_s']<y['capture_s'] for x,y in zip(frames,frames[1:]))
assert [st['pan_cmd_deg'] for st in m['stages']]==[20,15,10,5,0,-5,-10,-15,-20,0]
assert len(meta(bg)['frames'])==15
dark=np.median([read(bg,f) for f in meta(bg)['frames']],axis=0)
def bands(a):
 return np.stack([a[...,226:282,x:x+56].mean(axis=(-2,-1)) for x in (470,548,626)],axis=-1)
def aux(a):return a[...,378:422,616:656].mean()/a[...,378:422,496:536].mean()
def centroid(a):
 p=a[226:282,470:682].mean(axis=0).clip(min=0)
 return np.average(np.arange(470,682),weights=p)
print('background',bands(dark))
groups=[];mapping=[];photos=[]
for st in m['stages']:
 idx=st['index'];pan=st['pan_cmd_deg']
 assert len(st['frames'])==10
 imgs=np.stack([read(d,f) for f in st['frames']])
 med=np.median(imgs,axis=0);delta=med-dark
 b=bands(delta); per=bands(imgs)-bands(dark);ratios=per[:,2]/per[:,0]
 roi=imgs[:,226:282,470:682]
 mask=med[295:372,502:575]<65
 y,x=np.nonzero(mask)
 assert len(x)>0
 bbox=[int(np.quantile(x,.02)+502),int(np.quantile(y,.02)+295),int(np.quantile(x,.98)+502),int(np.quantile(y,.98)+295)]
 g=dict(stage=idx,phase=st['phase'],pan_cmd_deg=pan,tilt_cmd_deg=-5,estimated_elevation_deg=20,frames=10,left=b[0],center=b[1],right=b[2],right_over_left=b[2]/b[0],ratio_min=ratios.min(),ratio_max=ratios.max(),local_centroid_x_px=centroid(delta),lower_strip_ratio=aux(delta),raw_ratio=bands(med)[2]/bands(med)[0],focus_before=st['focus_before']['position'],focus_after=st['focus_after']['position'],over_249_pct=100*(roi>=250).mean(),foam_inner_bounds_px=' '.join(map(str,bbox)))
 groups.append(g);photos.append(d/st['frames'][4]['name'])
 print(idx,pan,' '.join(f'{g[k]:.4f}' for k in ('left','center','right','right_over_left','ratio_min','ratio_max','local_centroid_x_px','lower_strip_ratio','raw_ratio','over_249_pct')),bbox,g['focus_before'],g['focus_after'])
 for f,br in zip(st['frames'],per):
  j=int(abs(ts-f['capture_s']).argmin());td=abs(ts[j]-f['capture_s'])
  assert td<.15 and float(ss[j]['lamp_pan_cmd_deg'])==pan and float(ss[j]['lamp_tilt_cmd_deg'])==-5 and float(ss[j]['beam_est_elevation_deg'])==20 and ss[j]['lamp_pan_enabled']==ss[j]['lamp_tilt_enabled']=='1',(idx,td)
  mapping.append(dict(curtain_gray=f["curtain_gray"],stage=idx,phase=st['phase'],filename=f['name'],frame=f['frame'],capture_s=f['capture_s'],telemetry_offset_ms=td*1000,pan_cmd_deg=pan,tilt_cmd_deg=-5,estimated_elevation_deg=20,left=br[0],center=br[1],right=br[2],right_over_left=br[2]/br[0]))
print(len(ss),len(mapping),max(f['telemetry_offset_ms'] for f in mapping),ts[-1]-ts[0])

def save(name,rows):
 with (out/name).open('w',encoding='utf-8-sig',newline='') as fp:
  w=csv.DictWriter(fp,fieldnames=list(rows[0]));w.writeheader()
  for row in rows:w.writerow({k:round(float(v),6) if isinstance(v,(np.floating,float)) else v for k,v in row.items()})
def series(key):return np.array([g[key] for g in groups])
x=series('pan_cmd_deg')[:9]
r=series('right_over_left');c=series('local_centroid_x_px');q=series('lower_strip_ratio')
def regress(key):
 vals=series(key)
 y=vals[:9];slope,b=np.polyfit(x,y,1)
 sse=((y-slope*x-b)**2).sum()
 return dict(metric=key,slope_per_cmd_deg=slope,intercept=b,r2=1-sse/((y-y.mean())**2).sum(),sweep_zero=vals[4],return_zero=vals[9],return_minus_sweep=vals[9]-vals[4],span_first_minus_last=vals[0]-vals[8])
checks=[regress(k) for k in ['right_over_left','local_centroid_x_px','lower_strip_ratio','raw_ratio']]
for ent in checks: print(ent['metric'],[round(float(val),6) for key,val in ent.items() if key!='metric'])
print('ROI gray range',min(f['curtain_gray'] for f in frames),max(f['curtain_gray'] for f in frames))
print('return %',(r[9]/r[4]-1)*100,'endpoint %',(r[0]/r[8]-1)*100)
print('crossings',[(x[i]+(1-r[i])*(x[i+1]-x[i])/(r[i+1]-r[i])) for i in range(8) if (r[i]-1)*(r[i+1]-1)<0])
print('symmetry pts',[(int(x[i]),*(np.round([r[i]-r[4],r[8-i]-r[4]],5))) for i in range(4)])
save('stages.csv',groups);save('frames.csv',mapping);save('fit.csv',checks)
def chart(en):
 def tr(zh,eng):return eng if en else zh
 ink='#142f44';muted='#4e6575';teal='#007866';blue='#2356b5';amber='#9e5616';line='#d8e0e7'
 a=['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="688" viewBox="0 0 1200 688"><rect width="1200" height="688" fill="white"/><g font-family="Segoe UI, Microsoft YaHei, sans-serif">']
 def rect(x,y,w,h,c,r=0):a.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{c}" rx="{r}"/>')
 def txt(x,y,t,size=16,c=ink,w=400,anc='start'):a.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{w}" fill="{c}" text-anchor="{anc}">{t}</text>')
 def seg(x,y,u,v,c=line,w=1,dash='none'):a.append(f'<line x1="{x}" x2="{u}" y1="{y}" y2="{v}" stroke="{c}" stroke-width="{w}" stroke-dasharray="{dash}"/>')
 def dot(x,y,c,rad=5,white=False):a.append(f'<circle cx="{x}" cy="{y}" r="{rad}" fill="{("white" if white else c)}" stroke="{c if white else "white"}" stroke-width="2"/>')
 def X(p):return 100+(20-p)*18.25
 def Y(v):return 505-(v-.94)*2240
 txt(42,39,tr('实验 B    /    水平照明分布    •    约 2.4 m    /    标称上仰 20°    /    100 帧','EXPERIMENT B     /     HORIZONTAL LIGHT DISTRIBUTION     •     ~2.4 m     /     20° NOMINAL ELEVATION     /     100 FRAMES'),15,teal,700)
 txt(42,84,tr('灯头从左向右转，帘子右侧相对变亮','The right side brightens relative to the left as the lamp pans right'),31,ink,700)
 txt(42,120,tr('每档 10 帧。亮度比大于 1 表示右侧较亮，低于 1 表示左侧较亮。两排白帘取样得到一致的变化方向。','Each setting uses 10 frames. A ratio above 1 indicates a brighter right patch. Both parts of the curtain show the same trend.'),17,muted)
 txt(100,159,tr('右 / 左亮度比','Right / left brightness ratio'),16,ink,600)
 for i in range(8):
  v=.94+.02*i
  seg(100,Y(v),830,Y(v),muted if i==3 else line,1.25 if i==3 else 1,'5 5' if i==3 else 'none')
  txt(83,Y(v)+5,f'{v:.2f}',15,muted,400,'end')
 seg(X(0),Y(1.08),X(0),505,'#9babb5',1,'4 4')
 for p in x:
  seg(X(p),505,X(p),512,muted)
  txt(X(p),531,(f'{p:+d}' if p else '0'),16,ink,600 if p==0 else 400,'middle')
 for vals,clr in [(q,blue),(r,teal)]:
  for i in range(8):seg(X(x[i]),Y(vals[i]),X(x[i+1]),Y(vals[i+1]),clr,2.8,'7 4' if clr==blue else 'none')
  for i in range(9):dot(X(x[i]),Y(vals[i]),clr,4.8 if clr==blue else 6)
 dot(X(0),Y(r[9]),amber,7,True)
 txt(465,565,tr('水平指令（°）    左为正，右为负，按采集顺序排列','Pan command (°) in capture order, positive left and negative right'),16,ink,600,'middle')
 for px,clr,t,ring in [(100,teal,tr('上排白帘 · 主测','Upper patches'),False),(331,blue,tr('下排白帘 · 复核','Lower patches'),False),(563,amber,tr('上排 · 回正复测','Upper patches on return'),True)]:
  dot(px,605,clr,6,ring);txt(px+15,611,t,16,ink,500)
 rect(871,161,289,449,'#f0f5f6',14)
 txt(892,199,tr('主测亮度比变化','Upper-patch ratio'),17,muted,600)
 txt(892,244,f'{r[0]:.3f} → {r[8]:.3f}',30,teal,700)
 txt(892,272,tr('8 次调节均向同一方向变化','All 8 steps in one direction'),16)
 seg(892,296,1137,296,line)
 txt(892,331,tr('9 档线性拟合','Linear fit over 9 settings'),17,muted,600)
 txt(892,374,f"R² = {checks[0]['r2']:.3f}",31,ink,700)
 txt(892,404,tr('回正复测未计入拟合','Return excluded from fit'),16)
 seg(892,431,1137,431,line)
 txt(892,468,tr('两次 0° 亮度比相对差异','Relative change at 0°'),17,muted,600)
 txt(892,511,f'{100*abs(r[9]/r[4]-1):.2f}%',33,amber,700)
 txt(892,545,f'{r[4]:.4f} → {r[9]:.4f}',18)
 txt(892,576,tr('仅一次回正复测','One return check'),15,muted)
 seg(42,638,1158,638,line)
 txt(42,667,tr('比值基于扣除关灯背景后的灰度。图中角度为舵机指令，无法据此确定实际机械零点或光轴误差。','Ratios use background-subtracted grayscale values. Pan commands do not measure the physical angle or the optical axis.'),16,muted)
 a.append('</g></svg>')
 return ''.join(a)
for lang in ['zh','en']:(out/f'distribution_{lang}.svg').write_text(chart(lang=='en'),encoding='utf-8')

def deg(v):return (('+' if v>0 else '')+str(v)+'°')
def label(g):return ('回正复测 ' if g['phase']=='return' else '')+deg(g['pan_cmd_deg'])
table=''.join(f"""<tr class="{'flat' if g['phase']=='return' else ''}"><td>{label(g)}</td><td>{g['left']:.1f}</td><td>{g['center']:.1f}</td><td>{g['right']:.1f}</td><td>{g['right_over_left']:.4f}</td><td>{g['ratio_min']:.4f}–{g['ratio_max']:.4f}</td><td>{g['lower_strip_ratio']:.4f}</td><td>{g['local_centroid_x_px']:.2f}</td></tr>""" for g in groups)
pics=[dict(title=f"水平指令 {label(g)} · 标称上仰 20°",stats=f"左 {g['left']:.1f}　中 {g['center']:.1f}　右 {g['right']:.1f}　右 / 左 {g['right_over_left']:.4f}",src=base64.b64encode(p.read_bytes()).decode()) for g,p in zip(groups,photos)]
buttons=''.join(f'<button type="button" onclick="show({i})">{label(g)}</button>' for i,g in enumerate(groups))
html="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>实验 B · 灯头水平转向与帘面亮度</title>
<style>*{box-sizing:border-box}body{margin:0;background:#f3f6f7;color:#142f44;font:16px/1.7 "Segoe UI","Microsoft YaHei",sans-serif}main{max-width:1100px;margin:auto;padding:20px}section,header{background:white;border-radius:16px;padding:26px;margin:15px 0}h1,h2,h3{line-height:1.4;margin:0 0 14px}h1{font-size:30px}h2{font-size:22px}h3{font-size:18px}p{margin:8px 0}small,.muted{color:#526975}strong,.eyebrow{color:#007866}.eyebrow{font-weight:700;letter-spacing:1px}svg{width:100%;height:auto;display:block}button{font:inherit;font-size:14px;cursor:pointer;border:1px solid #c6d4db;border-radius:7px;background:white;color:#183649;padding:5px 10px;margin:3px}button[aria-pressed=true]{color:white;background:#007866;border-color:#007866}.wrap{overflow:auto}table{border-collapse:collapse;white-space:nowrap;font-variant-numeric:tabular-nums;width:100%;text-align:right}td,th{padding:7px 10px;border-bottom:1px solid #dfe7eb}td:first-child,th:first-child{text-align:left}th{background:#edf2f6}tr.flat{background:#fff3e1}#scene{position:relative;margin:14px auto 5px}img{display:block;width:100%}.box{position:absolute;top:34.87654%;width:4.86111%;height:8.64198%;outline:2px solid #6affdc}.box b{position:absolute;left:50%;transform:translateX(-50%);font-size:13px;color:#143448;background:#6affdc;bottom:106%;padding:1px 6px}#stats{font-variant-numeric:tabular-nums}#title{margin-top:14px}@media(max-width:640px){main{padding:5px}section,header{padding:14px}h1{font-size:24px}.chart svg{min-width:780px}.box b{font-size:11px}}</style>
<main><header><div class="eyebrow">移动照明机器人　/　实验 B　·　2026-12-04</div>
<h1>水平转动对帘面照明的影响</h1>
<p>25 cm 横放 LED 灯带，距帘子约 2.4 m。固定标称仰角 20°，水平指令由 +20° 逐档减至 −20°，正值向左。每隔 5° 采 10 张，最后从另一侧回到 0° 复测。共 100 张亮灯照片和 15 张关灯背景。第一次采集时光照异常，数据已排除。</p>
<p><strong>9 档亮度比连续上升，两处取样方向一致。</strong> 回正时左右亮度差较小。环境和背景处理会改变等亮点，因此保留现场确认的水平零点。</p></header>
<section><div class="wrap chart">CHART_HERE</div>
<h2>从测量中能看出什么</h2>
<p><strong>水平响应。</strong> 上排的右左比从 0.9584 升到 1.0743，下排从 0.9751 升到 1.0670。每向右调 5°，上排比值按线性拟合平均升高 0.0147。上排选区内亮度重心从 x = 574.48 移到 577.25 像素。这 2.77 像素只是取样范围内亮度权重的变化，不能当成光斑位移。</p>
<p><strong>左右对称性。</strong> 与扫描经过 0° 时相比，左转 20° 的比值变化为 −0.0526，右转 20° 为 +0.0633。两端响应幅度略有不同。帘子褶皱、房间反射和相机成像都可能影响差异。</p>
<p><strong>回正复测。</strong> 两次 0° 的主测比值为 1.0110 和 1.0167，相对差 0.56%，局部亮度重心相差 0.14 像素。只有一次反向复测，尚不能据此计算机械回差或长期重复精度。</p>
<p><strong>零点判断。</strong> 主测比值在 +5° 时最接近 1，线性插值的等亮点约为 +4.4°。不扣背景时，等亮点移到约 −5°。两种处理都显示向右转时右侧相对变亮，但无法可靠推断水平零点偏移。没有修改实机标定。</p></section>
<section><h2>查看每一档的原图</h2><p class="muted">每档展示第 5 张原图。绿色框为上排主测区，蓝色框为下排复核区。数字由整组 10 帧计算。</p>
<div>BUTTONS_HERE</div><h3 id="title"></h3><div id="scene"><img id="photo" alt="实验 B 原始照片及取样区域"><div class="box" style="left:40.7986%"><b>左</b></div><div class="box" style="left:47.5694%"><b>中</b></div><div class="box" style="left:54.3403%"><b>右</b></div><div class="box" style="left:43.0556%;top:58.333%;width:3.4722%;height:6.79%;outline-color:#74bcff"></div><div class="box" style="left:53.4722%;top:58.333%;width:3.4722%;height:6.79%;outline-color:#74bcff"></div></div><div id="stats"></div></section>
<section><h2>分档数据</h2><p>左、中、右为扣背景后的平均灰度增量。单帧范围为同一档 10 张照片各自计算的右左比最小值和最大值。</p><div class="wrap"><table><thead><tr><th>指令</th><th>左</th><th>中</th><th>右</th><th>右 / 左</th><th>单帧范围</th><th>下排右 / 左</th><th>重心 x (px)</th></tr></thead><tbody>ROWS_HERE</tbody></table></div></section>
<section><h2>方法与数据核验</h2><p>在 1152 × 648 的画面里，取各档 10 张图逐像素灰度中位数，减去更换吸音棉后拍摄的 15 张关灯背景中位数。主测取 y ∈ [226,282)，三块区域的 x 起点分别为 470、548、626，宽均为 56。下排复核取 y ∈ [378,422)，两块区域 x 起点为 496、616，宽均为 40。重心按上排 x ∈ [470,682) 各列平均灰度增量的非负部分加权。JPEG 灰度不能换算为勒克斯。</p>
<p>100 帧均通过文件校验、帧号和采集时间检查，与最近设备采样的时差均小于 50 ms，水平、俯仰指令均匹配。帘面选区原始灰度在 90.98 至 95.18 之间，各档采集前后对焦读数均为 420。共 668 个设备采样、10 个标记，无漏采。相机云台未使能，推杆方向始终为零，底盘离线，无轮速反馈。结束时灯头水平与俯仰指令均为 0°，标称上仰 15°，已释放输出。</p></section></main>
<script>const pics=PICTURES_HERE;function show(i){let p=pics[i];document.getElementById('title').textContent=p.title;document.getElementById('photo').src='data:image/jpeg;base64,'+p.src;document.getElementById('stats').textContent=p.stats;document.querySelectorAll('button').forEach((b,k)=>b.setAttribute('aria-pressed',k===i?'true':'false'))}show(4)</script></html>"""
(out/'view.html').write_text(html.replace('BUTTONS_HERE',buttons).replace('ROWS_HERE',table).replace('CHART_HERE',chart(False)).replace('PICTURES_HERE',json.dumps(pics,ensure_ascii=False)),encoding='utf-8')

