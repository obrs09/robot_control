import sys,types,math,statistics as st,collections,json
from pathlib import Path
out=Path(__file__).resolve().parent if '__file__' in globals() and __file__!='<stdin>' else Path('outputs/experiment_H_20261204').resolve()
sys.path.insert(0,str(out.parents[1]/'hardware/console'))
sys.modules['serial']=types.ModuleType('serial')
from person_view import follow_points, camera_ray
from person_follow import PersonFollow
def read(k):
 return json.loads((out/'raw'/(k+'.json')).read_text())
import csv, numpy as np
# Offline replay. The origin stays at the axle midpoint. No hardware I/O.
def signal(data,r):
 z=PersonFollow()
 z.pose=(0.,0.,0.)
 capture=r['stamp'];now=capture+r['age'];position=data['initial'][0]
 z.base_history.append((capture,z.pose))
 z.camera_history.append((capture,tuple(position)))
 obs=dict(width=1152,height=648,capture=capture,sequence=r['seq'],people=r['people'],fresh=True)
 return z.observe((now,dict(position=position,ready=True,enabled=[True,True])),obs,dict(tracking_calibration=data['layout']),data['tray'],now,0,feet=True)
def calibrate(k,ref_cm):
 data=read(k)
 z=PersonFollow();z.pose=(0.,0.,0.)
 base=dict(direction=None,requested_wheels=[0,0],zero_pending=False)
 for i,r in enumerate(data['rows']):
  try:sig=signal(data,r)
  except ValueError:
   z.sights.clear();continue
  z.sights.append(sig);z.problem=''
  if len(z.sights)<3:continue
  try:z.lock(ref_cm/100.,3.,1,base,r['stamp']+r['age'])
  except ValueError:continue
  return z.heights,i,[q['seq'] for q in data['rows'][i-2:i+1]]
 raise ValueError('No stable triplet')
heights,cut,ids=calibrate('ref200',200)
print('calibration',cut,ids,heights)
def evaluate(k,ref_cm,calib=False):
 data=read(k)
 assert data['initial']==read('ref200')['initial'] and data['layout']==read('ref200')['layout']
 res=[]
 for i,r in enumerate(data['rows']):
  rec=dict(station=k,truth_cm=ref_cm,seq=r['seq'],t_s=r['t'],n_people=len(r['people']),ankle_y=None,shoulder_y=None,foot_cm=None,shoulder_cm=None,estimated_cm=None,error_cm=None,status='')
  res.append(rec)
  if calib and i<=cut:rec['status']='calibration';continue
  try:
   sig=signal(data,r)
   rec['shoulder_y'],rec['ankle_y']=[v[1] for v in r['people'][0]['follow_points']]
   for nm,ray,h in [('foot_cm',sig.foot,heights[0]),('shoulder_cm',sig.ray,heights[1])]:
    rec[nm]=100*math.hypot(*sig.at((h-sig.origin[2])/ray[2],ray)[:2])
   # Separate snapshots share the same calibration, with no continuity across stations.
   z=PersonFollow();z.pose=(0.,0.,0.);z.heights=heights
   z.locate(sig)
   rec.update(estimated_cm=z.estimate*100,error_cm=z.estimate*100-ref_cm,status='valid')
  except ValueError as e:rec['status']=str(e)
 print(k,collections.Counter(r['status'] for r in res))
 for nm in ['ankle_y','foot_cm','shoulder_cm','estimated_cm','error_cm']:
  xs=[r[nm] for r in res if r[nm]!=None]
  if xs:print(nm,len(xs),np.round(np.percentile(xs,[0,25,50,75,100]),2),round(st.mean(xs),2))
 return res
def summarise(rows):
 pool=[r for r in rows if r['status']!='calibration']
 ok=[r for r in pool if r['status']=='valid']
 def metrics(kk):
  a=[r[kk] for r in ok if r[kk]!=None];return np.array(a)
 err=metrics('error_cm');est=metrics('estimated_cm')
 def rnd(v):return round(float(v),3)
 stcount=collections.Counter(r['status'] for r in pool)
 return dict(station=pool[0]['station'],truth_cm=pool[0]['truth_cm'],recorded=len(rows),calibration=len(rows)-len(pool),evaluated=len(pool),accepted=len(ok),accepted_pct=rnd(100*len(ok)/len(pool)),median_cm=rnd(np.median(est)) if len(ok) else None,mean_cm=rnd(est.mean()) if len(ok) else None,bias_cm=rnd(err.mean()) if len(ok) else None,mae_cm=rnd(np.mean(abs(err))) if len(ok) else None,rmse_cm=rnd(np.mean(err**2)**.5) if len(ok) else None,within10cm_total=int(sum(abs(err)<=10)),reasons=json.dumps({k:v for k,v in stcount.items() if k!='valid'},ensure_ascii=False))
def save(name,rows):
 with (out/name).open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def write_results(groups):
 allrows=[];summary=[]
 for k,cm in groups:
  data=read(k)
  assert all(b['seq']>a['seq'] and b['stamp']>a['stamp'] for a,b in zip(data['rows'],data['rows'][1:]))
  rr=evaluate(k,cm,k=='ref200')
  if k!='ref200':assert not set(ids).intersection(r['seq'] for r in rr)
  allrows.extend(rr);summary.append(summarise(rr))
 save('frames.csv',allrows);save('summary.csv',summary)
 checks=[r for r in allrows if r['station']!='ref200']
 print('per station',summary)
 if checks:
  print('pooled',summarise(checks))
 (out/'calibration.json').write_text(json.dumps(dict(reference_cm=200,frame_ids=ids,ankle_plane_m=heights[0],shoulder_plane_m=heights[1],units='z relative to the retracted lamp pivot',command=read('ref200')['initial'][0],excluded=['far235 (previous angle)'],mode='static offline replay'),indent=2),encoding='utf-8')
 return allrows,summary
def diagnostics(rows):
 results=[]
 for k in dict.fromkeys(r['station'] for r in rows):
  z=[r for r in rows if r['station']==k and r['foot_cm'] is not None and r['shoulder_cm'] is not None]
  if not z:continue
  d=z[0]['truth_cm']
  a=dict(station=k,truth_cm=d,usable_pairs=len(z))
  for key in ['foot_cm','shoulder_cm']:
   raw=np.array([r[key] for r in z])
   a[key+'_median']=round(float(np.median(raw)),3)
   a[key+'_mae']=round(float(np.mean(abs(raw-d))),3)
   a[key+'_sd']=round(float(np.std(raw,ddof=1)),3) if len(raw)>1 else None
  results.append(a)
 if results:save('landmarks.csv',results)
 print('landmark checks',results)
 return results

records,stats=write_results([('test165',165),('ref200',200),('test235',235)])
diagnostic=diagnostics(records)
test=[r for r in records if r['station']!='ref200']
agg=summarise(test);agg['station']='pooled_165_235';agg['truth_cm']=agg['median_cm']=agg['mean_cm']=''
save('validation.csv',[agg])
for nm in ('foot_cm','shoulder_cm'):
 a=[abs(r[nm]-r['truth_cm']) for r in test if r[nm]!=None]
 print(nm,len(a),np.mean(a),np.median(a))
print('per station hits in 10 cm',[r['within10cm_total'] for r in stats])

def chart(english):
 def tr(zh,eng):return eng if english else zh
 ink='#142f44';muted='#4e6575';teal='#007866';blue='#2356b5';amber='#9e5616';line='#d8e0e7'
 a=['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="790" viewBox="0 0 1200 790"><rect width="1200" height="790" fill="white"/><g font-family="Segoe UI, Microsoft YaHei, sans-serif">']
 def rect(x,y,w,h,c,r=0):a.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{c}" rx="{r}"/>')
 def txt(x,y,t,size=16,c=ink,w=400,anc='start'):a.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{w}" fill="{c}" text-anchor="{anc}">{t}</text>')
 def seg(x,y,u,v,c=line,w=1,dash='none'):a.append(f'<line x1="{x}" x2="{u}" y1="{y}" y2="{v}" stroke="{c}" stroke-width="{w}" stroke-dasharray="{dash}"/>')
 def dot(x,y,c,rad=5,white=False):a.append(f'<circle cx="{x}" cy="{y}" r="{rad}" fill="{("white" if white else c)}" stroke="{c if white else "white"}" stroke-width="2"/>')

 txt(44,40,tr('实验 H    /    单目测距    /    2026.12.04','EXPERIMENT H    /    MONOCULAR RANGING    /    04 DEC 2026'),16,teal,650)
 txt(44,88,tr('两个独立站位中，半数画面通过了测距检查','Half of the test frames passed the range checks'),33,ink,700)
 txt(44,123,tr('固定相机，标称上仰 17°。在 200 cm 处标定一次，在 165 cm 和 235 cm 处独立验证。','Fixed camera at nominal +17° elevation. Calibrated once at 200 cm and tested at 165 cm and 235 cm.'),18,muted)
 for j,(label,en,val) in enumerate([('给出距离的帧','Frames with an estimate','34 / 68'),('平均绝对误差','Mean absolute error','11.64 cm'),('平均有符号误差','Mean signed error','−10.54 cm'),('均方根误差','Root mean square error','14.89 cm')]):
  x=44+282*j
  rect(x,154,265,98,'#eff5f6',9);txt(x+17,185,tr(label,en),16,muted,550);txt(x+17,229,val,29,ink,650)
 txt(44,297,tr('独立验证点的逐帧距离误差','Per-frame error at the two test distances'),22,ink,650)
 txt(1150,297,tr('负值代表估得偏近','Negative values indicate underestimation'),16,muted,400,'end')
 def xx(e):return 222+(e+35)*17.5
 for e in range(-35,11,5):
  seg(xx(e),325,xx(e),510,ink if e==0 else line,1.6 if e==0 else 1)
  txt(xx(e),536,str(e),14,muted,400,'middle')
 txt(1045,536,'cm',15,muted)
 for j,(d,y) in enumerate([(165,370),(235,465)]):
  rr=[r for r in test if r['truth_cm']==d and r['status']=='valid']
  txt(44,y-3,str(d)+' cm',21,ink,650)
  txt(44,y+22,tr('有效 ','Valid ')+f'{len(rr)} / 34',16,muted)
  seg(xx(-35),y,xx(10),y,line,1)
  for i,r in enumerate(rr):
   dot(xx(r['error_cm']),y+((i%7)-3)*7,teal if j==0 else blue,5)
  txt(1150,y+6,f"MAE {np.mean([abs(r['error_cm']) for r in rr]):.1f} cm",16,ink,600,'end')
 txt(44,588,tr('全部 68 帧的去向','Outcomes for all 68 test frames'),21,ink,650)
 x=44
 for n,c,zh,en in [(34,teal,'通过','Accepted'),(29,'#b05f21','肩踝不一致','Disagreement'),(5,'#677986','缺失','N/A')]:
  w=1112*n/68
  rect(x,610,w-2,43,c,3);txt(x+w/2,638,tr(zh,en)+' '+str(n),15,'white',600,'middle')
  x+=w
 txt(44,700,tr('其余 5 帧没有完整的肩踝关键点。误差仅按通过的 34 帧统计，其中 20 帧的绝对误差不超过 10 cm。','Five frames lacked complete landmarks. Of the 34 accepted estimates, 20 were within 10 cm of the measured distance.'),17,muted)
 txt(44,735,tr('基于实机图像的独立逐帧离线计算，散点的纵向错开仅用于展示。200 cm 组不计入验证。','Static offline replay of real camera observations. Points are jittered vertically. The 200 cm group is excluded.'),16,muted)
 txt(44,763,tr('单人、单次站位，连续画面相关。未启用底盘跟随。','One participant and one run per distance. Consecutive frames are correlated. Base following was disabled.'),16,muted)
 a.append('</g></svg>')
 (out/('comparison_'+('en' if english else 'zh')+'.svg')).write_text(''.join(a),encoding='utf-8')
chart(False);chart(True)

