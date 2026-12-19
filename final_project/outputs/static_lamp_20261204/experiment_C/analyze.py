from pathlib import Path
from PIL import Image
import numpy as np
import hashlib,json,csv,base64
out=Path(__file__).resolve().parent if '__file__' in globals() and __file__!='<stdin>' else Path('outputs/static_lamp_20261204/experiment_C')
d=out/'raw'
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
assert len(markers)==len(m['stages'])==20
for k in ('lamp_pan_enabled','camera_pan_enabled','camera_tilt_enabled','lift_direction','missed_samples','dropped_events','base_online'):
 assert all(r[k]=='0' for r in ss),k
assert all(r[k]=='' for r in ss for k in ('wheel_cmd_left_mm_s','wheel_cmd_right_mm_s'))
ts=np.array([float(r['monotonic_s']) for r in ss])
frames=[f for st in m['stages'] for f in st['frames']]
assert len(set(f['frame'] for f in frames))==len(frames)==120 and all(x['capture_s']<y['capture_s'] for x,y in zip(frames,frames[1:]))
assert [st['tilt_cmd_deg'] for st in m['stages']]==[-15,0,15,0]*5
assert [c['command'] for c in m['commands']]==[-5,-10,-15,-10,-5,0,5,10,15,10,5,0]*5
assert all(c['axis']=='tilt' for c in m['commands'])
assert all(float(row['lamp_pan_cmd_deg'])==0 for row in ss)
assert len(meta(bg)['frames'])==15
dark=np.median([read(bg,f) for f in meta(bg)['frames']],axis=0)
def save(name,rows):
 with (out/name).open('w',encoding='utf-8-sig',newline='') as fp:
  w=csv.DictWriter(fp,fieldnames=list(rows[0]));w.writeheader()
  for row in rows:w.writerow({k:round(float(v),6) if isinstance(v,(np.floating,float)) else v for k,v in row.items()})

def bands(a):
 return np.stack([a[...,y:y+56,469:625].mean(axis=(-2,-1)) for y in (229,375,485)],axis=-1)
def profile(a):
 return np.concatenate([a[...,205:555,467:492],a[...,205:555,578:623]],axis=-1).mean(-1)
print('background',bands(dark))
groups=[];mapping=[];photos=[]
for i,st in enumerate(m['stages']):
 idx=st['index'];t=st['tilt_cmd_deg'];home=st['phase']=='home'
 assert idx==i+1 and st['cycle']==i//4+1 and st['approach']==('from_above' if i%4<2 else 'from_below')
 assert home==(t==0) and len(st['frames'])==(10 if home else 2)
 imgs=np.stack([read(d,f) for f in st['frames']])
 med=np.median(imgs,axis=0);delta=med-dark
 b=bands(delta); per=bands(imgs)-bands(dark);ratios=per[:,2]/per[:,0]
 roi=np.concatenate([imgs[:,y:y+56,469:625] for y in (229,375,485)],axis=1)
 p=profile(delta).clip(min=0)
 centroid=np.average(np.arange(205,555),weights=p)
 side=np.concatenate([delta[:,467:492],delta[:,578:623]],axis=1)
 mask=med[295:372,502:575]<65
 y,x=np.nonzero(mask)
 bbox=[int(np.quantile(x,.02)+502),int(np.quantile(y,.02)+295),int(np.quantile(x,.98)+502),int(np.quantile(y,.98)+295)]
 common=dict(stage=idx,cycle=st['cycle'],phase=st['phase'],approach=st['approach'],tilt_cmd_deg=t,estimated_elevation_deg=15-t)
 g=dict(**common,frames=len(imgs),upper=b[0],middle=b[1],lower=b[2],lower_over_upper=b[2]/b[0],frame_ratio_mean=np.mean(ratios),frame_ratio_sd=np.std(ratios,ddof=1),local_centroid_y_px=centroid,side_ratio=side[485:541].mean()/side[229:285].mean(),raw_ratio=bands(med)[2]/bands(med)[0],focus_before=st['focus_before']['position'],focus_after=st['focus_after']['position'],over_249_pct=100*(roi>=250).mean(),foam_inner_bounds_px=' '.join(map(str,bbox)))
 groups.append(g);photos.append(d/st['frames'][4 if home else 0]['name'])
 print(idx,15-t,' '.join(f'{g[k]:.5f}' for k in ('upper','lower','lower_over_upper','frame_ratio_sd','local_centroid_y_px','side_ratio','raw_ratio')),bbox,g['focus_before'],g['focus_after'])
 for f,br in zip(st['frames'],per):
  j=int(abs(ts-f['capture_s']).argmin());td=abs(ts[j]-f['capture_s'])
  assert td<.15 and float(ss[j]['lamp_pan_cmd_deg'])==0 and float(ss[j]['lamp_tilt_cmd_deg'])==t and float(ss[j]['beam_est_elevation_deg'])==15-t and ss[j]['lamp_tilt_enabled']=='1',(idx,td)
  mapping.append(dict(**common,filename=f['name'],frame=f['frame'],capture_s=f['capture_s'],telemetry_offset_ms=td*1000,curtain_gray=f['curtain_gray'],upper=br[0],middle=br[1],lower=br[2],lower_over_upper=br[2]/br[0]))
print('samples, frames, max gap ms, duration',len(ss),len(mapping),max(f['telemetry_offset_ms'] for f in mapping),ts[-1]-ts[0])
def batch(key):return np.array([g[key] for g in groups]).reshape(5,4)
def homevals(key):return batch(key)[:,[1,3]]
def summary(key):
 vals=homevals(key);a,b=vals.T;dif=b-a
 return dict(metric=key,from_above_mean=a.mean(),from_above_sd=a.std(ddof=1),from_below_mean=b.mean(),from_below_sd=b.std(ddof=1),overall_mean=vals.mean(),overall_sd=vals.std(ddof=1),cv_pct=100*vals.std(ddof=1)/vals.mean(),paired_diff_mean=dif.mean(),paired_diff_sd=dif.std(ddof=1),paired_diff_relative_pct=100*dif.mean()/a.mean(),last_minus_first_cycle=vals[-1].mean()-vals[0].mean())
keys=['lower_over_upper','local_centroid_y_px','raw_ratio','side_ratio','frame_ratio_mean']
stats=[summary(k) for k in keys]
for g in stats:print(g['metric'],[round(float(v),6) for v in list(g.values())[1:]])
R=batch('lower_over_upper')
a,b=homevals('lower_over_upper').T
Y=homevals('local_centroid_y_px')
print('paired',b-a,'endpoints',R[:,0].mean(),R[:,2].mean(),'range',min(f['curtain_gray'] for f in frames),max(f['curtain_gray'] for f in frames))
pairs=[dict(cycle=i+1,at_30=R[i,0],home_from_above=a[i],at_0=R[i,2],home_from_below=b[i],diff_below_minus_above=b[i]-a[i],relative_diff_pct=100*(b[i]/a[i]-1),y_above=Y[i,0],y_below=Y[i,1]) for i in range(5)]
save('stages.csv',groups);save('frames.csv',mapping);save('statistics.csv',stats);save('paired_returns.csv',pairs)

intensities=(homevals('upper')+homevals('middle')+homevals('lower'))/3
change_pct=100*(intensities[-1].mean()/intensities[0].mean()-1)
ratio_pct=100*((a[-1]+b[-1])/(a[0]+b[0])-1)
ratios=homevals('lower_over_upper').reshape(-1)
clock=np.array([np.mean([f['capture_s'] for f in st['frames']]) for st in m['stages'] if st['phase']=='home'])
tt=clock-clock[0];direction=np.tile([0.,1.],5)
def direction_fit(vals):
 co=np.linalg.lstsq(np.column_stack((np.ones(10),tt,direction)),vals,rcond=None)[0]
 return dict(intercept=co[0],slope_per_second=co[1],difference_adjusted=co[2],pct_adjusted_vs_above_mean=100*co[2]/vals[::2].mean())
adjusted=direction_fit(ratios)
print('mean intensity per cycle',intensities.mean(axis=1),'mean ratio per cycle',(a+b)/2,'intensity change %, ratio change %',change_pct,ratio_pct)
print('time corrected',adjusted,'raw ratio',direction_fit(homevals('raw_ratio').flatten()))
print('endpoint avg percent',100*(R[:,2].mean()/R[:,0].mean()-1),'order check',np.all((R[:,0]<np.minimum(a,b))&(R[:,2]>np.maximum(a,b))))
save('time_adjustment.csv',[dict(metric=key,**direction_fit(homevals(key).flatten())) for key in keys])
def chart(en):
 def tr(zh,eng):return eng if en else zh
 ink='#142f44';muted='#4e6575';teal='#007866';blue='#2356b5';amber='#9e5616';line='#d8e0e7'
 svg=['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="688" viewBox="0 0 1200 688"><rect width="1200" height="688" fill="white"/><g font-family="Segoe UI, Microsoft YaHei, sans-serif">']
 def rect(x,y,w,h,c,r=0):svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{c}" rx="{r}"/>')
 def txt(x,y,t,size=16,c=ink,w=400,anc='start'):svg.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{w}" fill="{c}" text-anchor="{anc}">{t}</text>')
 def seg(x,y,u,v,c=line,w=1,dash='none'):svg.append(f'<line x1="{x}" x2="{u}" y1="{y}" y2="{v}" stroke="{c}" stroke-width="{w}" stroke-dasharray="{dash}"/>')
 def dot(x,y,c,rad=5,white=False):svg.append(f'<circle cx="{x}" cy="{y}" r="{rad}" fill="{("white" if white else c)}" stroke="{c if white else "white"}" stroke-width="2"/>')
 def X(i):return 170+149*i
 def V(v):return 501-(v-1.050)*26500
 txt(43,39,tr('实验 C    /    灯头俯仰回中    •    5 轮    /    10 次回中    /    100 张回中照片','EXPERIMENT C     /     TILT RETURN TEST     •     5 CYCLES     /     10 RETURNS     /     100 RETURN FRAMES'),15,teal,700)
 txt(43,86,tr('从下方回中时，帘子下部在 5 轮中都相对更亮','Returning from below gave a higher ratio in all five cycles'),32,ink,700)
 txt(43,122,tr('同样回到标称仰角 15°，比较帘子下部与上部的亮度比。每个点由同一次回中的 10 张照片计算。','Both paths return to a nominal 15° elevation. Each point uses 10 frames from one return to compare lower and upper patches.'),17,muted)
 txt(105,160,tr('下部 / 上部亮度比','Lower / upper brightness ratio'),16,ink,600)
 for i in range(7):
  v=1.05+i*.002
  seg(105,V(v),832,V(v),line)
  txt(90,V(v)+5,f'{v:.3f}',15,muted,400,'end')
 seg(542.5,V(1.062),542.5,V(1.05),'#98abb5',1.3,'4 5')
 for i in range(5):
  px=X(i)
  seg(px,V(a[i]),px,V(b[i]),'#a9c5c8',3)
  dot(px,V(a[i]),blue,7)
  dot(px,V(b[i]),teal,7)
  txt(px,V(b[i])-15,f'{b[i]:.4f}',15,teal,600,'middle')
  txt(px,V(a[i])+27,f'{a[i]:.4f}',15,blue,600,'middle')
  txt(px,530,tr(f'第 {i+1} 轮',f'Cycle {i+1}'),16,ink,600,'middle')
 txt(320,560,tr('对焦读数 420','Focus reading 420'),15,muted,400,'middle')
 txt(690,560,tr('对焦读数 540','Focus reading 540'),15,muted,400,'middle')
 for px,clr,t in [(110,teal,tr('从下方回中    0° → 15°','From below    0° → 15°')),(476,blue,tr('从上方回中    30° → 15°','From above    30° → 15°'))]:
  dot(px,603,clr,6);txt(px+16,609,t,17,ink,600)
 rect(870,160,289,451,'#f1f5f7',15)
 txt(892,197,tr('两种回中方向的平均差异','Relative gap between means'),17,muted,600)
 txt(892,244,f"{stats[0]['paired_diff_relative_pct']:+.2f}%",37,teal,700)
 txt(892,272,tr('从下方回中时的比值更高','Higher when rising to home'),16)
 seg(892,296,1138,296,line)
 txt(892,330,tr('同方向重复性 · 变异系数','Within-path variation (CV)'),17,muted,600)
 txt(892,368,tr('从上方','From above'),16,ink)
 txt(1137,368,f'{100*a.std(ddof=1)/a.mean():.3f}%',22,blue,700,'end')
 txt(892,405,tr('从下方','From below'),16,ink)
 txt(1137,405,f'{100*b.std(ddof=1)/b.mean():.3f}%',22,teal,700,'end')
 seg(892,432,1138,432,line)
 txt(892,468,tr('第 1 轮至第 5 轮','Cycle 1 to cycle 5'),17,muted,600)
 txt(892,510,tr('平均灰度增量','Mean signal'),16)
 txt(1137,510,f'{change_pct:.2f}%',21,ink,700,'end')
 txt(892,550,tr('平均亮度比','Mean ratio'),16)
 txt(1137,550,f'{ratio_pct:.2f}%',21,ink,700,'end')
 txt(892,585,tr('每轮均取两次回中的平均值','Both returns averaged by cycle'),15,muted)
 seg(43,636,1157,636,line)
 txt(43,667,tr('每轮先从上方回中，再从下方回中。纵轴局部放大。结果描述帘面相对亮度的重复性，无法直接换算成机械回差角。','Each cycle started from above. The zoomed scale shows relative light distribution. Mechanical backlash was not measured.'),16,muted)
 a_svg='</g></svg>'
 return ''.join(svg)+a_svg
for lang in ['zh','en']:(out/f'distribution_{lang}.svg').write_text(chart(lang=='en'),encoding='utf-8')

def label(g):
 if g['phase']=='end':return f"{g['estimated_elevation_deg']}° 端点"
 return '30° 回中' if g['approach']=='from_above' else '0° 回中'
pics=[dict(title=f"第 {g['cycle']} 轮 · {label(g)} · 标称仰角 {g['estimated_elevation_deg']}°",stats=f"上 {g['upper']:.2f}　中 {g['middle']:.2f}　下 {g['lower']:.2f}　下 / 上 {g['lower_over_upper']:.4f}　对焦读数 {g['focus_before']}",src=base64.b64encode(p.read_bytes()).decode()) for g,p in zip(groups,photos)]
buttons=''.join(('<div>第 '+str(g['cycle'])+' 轮　' if i%4==0 else '')+f'<button type="button" onclick="show({i})">{label(g)}</button>'+('</div>' if i%4==3 else '') for i,g in enumerate(groups))
table=''.join(f"""<tr><td>{i+1}</td><td>{R[i,0]:.4f}</td><td>{a[i]:.4f}</td><td>{R[i,2]:.4f}</td><td>{b[i]:.4f}</td><td>{100*(b[i]/a[i]-1):+.3f}%</td><td>{Y[i,1]-Y[i,0]:+.3f}</td></tr>""" for i in range(5))
html="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>实验 C · 灯头回中重复性</title>
<style>*{box-sizing:border-box}body{margin:0;background:#f3f6f7;color:#142f44;font:16px/1.7 "Segoe UI","Microsoft YaHei",sans-serif}main{max-width:1100px;margin:auto;padding:20px}section,header{background:white;border-radius:16px;padding:26px;margin:15px 0}h1,h2,h3{line-height:1.4;margin:0 0 14px}h1{font-size:30px}h2{font-size:22px}h3{font-size:18px}p{margin:8px 0}small,.muted{color:#526975}strong,.eyebrow{color:#007866}.eyebrow{font-weight:700;letter-spacing:1px}svg{width:100%;height:auto;display:block}button{font:inherit;font-size:14px;cursor:pointer;border:1px solid #c6d4db;border-radius:7px;background:white;color:#183649;padding:5px 10px;margin:3px}button[aria-pressed=true]{color:white;background:#007866;border-color:#007866}.wrap{overflow:auto}table{border-collapse:collapse;white-space:nowrap;font-variant-numeric:tabular-nums;width:100%;text-align:right}td,th{padding:7px 10px;border-bottom:1px solid #dfe7eb}td:first-child,th:first-child{text-align:left}th{background:#edf2f6}tr.flat{background:#fff3e1}#scene{position:relative;margin:14px auto 5px}img{display:block;width:100%}.box{position:absolute;left:40.712%;width:13.542%;height:8.642%;outline:2px solid #6affdc}.box b{position:absolute;right:104%;font-size:13px;color:#143448;background:#6affdc;top:0;padding:1px 6px}#stats{font-variant-numeric:tabular-nums}#title{margin-top:14px}@media(max-width:640px){main{padding:5px}section,header{padding:14px}h1{font-size:24px}.chart svg{min-width:780px}.box b{font-size:11px}}</style>
<main><header><div class="eyebrow">移动照明机器人　/　实验 C　·　2026-12-04</div>
<h1>灯头回到相同指令时，照明分布有多稳定？</h1>
<p>横放的 LED 灯带长约 25 cm，距帘子约 2.4 m。灯头水平轴保持正前方，仅俯仰轴运动。每轮按标称仰角 15° → 30° → 15° → 0° → 15° 往返，共 5 轮。每次回中等待 3.4 秒以上，再取 10 帧。端点各拍 2 帧用于检查运动效果。</p>
<p><strong>从同一方向回中时，5 次亮度比的变异系数均小于 0.1%。</strong> 两种方向之间有小幅、稳定的差异。由下往上回中后，下部相对上部更亮，5 轮均如此。</p></header>
<section><div class="wrap chart">CHART_HERE</div>
<h2>同方向重复性与回程差异</h2>
<p>取下部除以上部的灰度增量比 R。每次回中算一个 R，按方向各取 5 次。由 30° 向下回中的均值为 1.05228，样本标准差 0.00035。由 0° 向上回中的均值为 1.05889，样本标准差 0.00092。变异系数为样本标准差除以均值。</p>
<p>两方向均值差为 0.00661，相对前者高 0.63%。每轮差异为 0.48% 至 0.73%。吸音棉两侧白帘的局部亮度重心平均下移 0.24 像素。作为参照，30° 与 0° 端点的平均 R 分别为 0.9526 和 1.1691，每轮两个端点都夹住了两次回中的比值。</p>
<div class="wrap"><table><thead><tr><th>轮次</th><th>30° 端点</th><th>30° → 15°</th><th>0° 端点</th><th>0° → 15°</th><th>相对差</th><th>重心差 (px)</th></tr></thead><tbody>ROWS_HERE</tbody></table></div>
<p class="muted">表中相对差用从上方回中的比值作分母。重心差为从下方回中减去从上方回中，图像向下为正。</p></section>
<section><h2>核对亮度和对焦变化</h2>
<p>从第一轮到第五轮，回中时上、中、下三块区域的平均灰度增量降低了 6.06%，两方向的平均亮度比变化为 −0.02%。相机对焦读数在第 4 轮改为 540，前 3 轮为 420。各轮内两次回中的对焦读数一致，变化前后方向差都存在。只凭图像无法区分灯带输出和相机成像变化。</p>
<p>用采集时刻与回中方向做线性回归，扣除线性时间趋势后，方向差约 0.63%。改用两侧白帘取样为 0.64%，不扣背景时约为 0.55%。这三种检查使用同一批照片。每轮固定先从上方回中，时序因素仍可能影响结果。</p>
<p><strong>结论范围</strong>　结果支持短时间内的照明分布重复性。舵机没有实测轴角，固定取样区的亮度重心也不能代表完整光斑中心。这些数据无法单独确认齿轮间隙、机械回差角或绝对指向精度。</p></section>
<section><h2>逐轮查看原始画面</h2><p class="muted">端点显示第 1 帧，回中显示第 5 帧。框线标出统计区域，读数来自对应整组。</p>
<div>BUTTONS_HERE</div><h3 id="title"></h3><div id="scene"><img id="photo" alt="帘面与取样框"><div class="box" style="top:35.34%"><b>上</b></div><div class="box" style="top:57.87%"><b>中</b></div><div class="box" style="top:74.85%"><b>下</b></div></div><div id="stats"></div></section>
<section><h2>计算与设备记录</h2><p>沿用实验 A 的 1152 × 648 画面。分别取同组与 15 张关灯背景的逐像素灰度中位数，再相减。三块区域 x ∈ [469,625)，y 分别在 [229,285)、[375,431)、[485,541)。取 y ∈ [205,555) 时吸音棉左右两条白帘的逐行平均正增量，加权计算局部重心。亮度单位为 8 位 JPEG 灰度，不能换算为勒克斯。</p>
<p>约 106 秒内共 1,060 条设备采样、20 个标记，无漏采。100 张回中图和 20 张端点图通过校验、时间和指令核对，距最近一次采样均小于 50 ms。灯头水平轴、相机双轴均未使能，推杆方向始终为零。底盘离线，轮速不可观测。结束时灯头两轴指令为 0°，标称仰角 15°，输出已释放。</p></section></main>
<script>const pics=PICTURES_HERE;function show(i){let p=pics[i];document.getElementById('title').textContent=p.title;document.getElementById('photo').src='data:image/jpeg;base64,'+p.src;document.getElementById('stats').textContent=p.stats;document.querySelectorAll('button').forEach((b,k)=>b.setAttribute('aria-pressed',k===i?'true':'false'))}show(1)</script></html>"""
(out/'view.html').write_text(html.replace('BUTTONS_HERE',buttons).replace('ROWS_HERE',table).replace('CHART_HERE',chart(False)).replace('PICTURES_HERE',json.dumps(pics,ensure_ascii=False)),encoding='utf-8')

