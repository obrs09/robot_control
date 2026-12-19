from pathlib import Path
import csv,json,numpy as np
out=Path(__file__).resolve().parent if '__file__' in globals() and __file__!='<stdin>' else Path('outputs/experiment_DF_20261204_lowlight')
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

conditions=['front','dark','led']
drows=[]
for k in conditions:
 if not (out/'raw'/(k+'.csv')).exists():continue
 rs=read(k)
 assert len(set(r['seq'] for r in rs))==len(rs)
 for w in ('core','full'):
  for m in ('person','face'):
   d=summary(k,rs,m,w)
   drows.append(d)
   print(k,w,m,'frames',d['n'],'any reliable',d['any_reliable'],'zone',d['reliable_at_position'],'single',d['single_at_position'],'gray',round(d['mean_gray'],1))
save('D_summary.csv',drows)

from pathlib import Path
import numpy as np
import csv,json,math
out=Path(__file__).resolve().parent if '__file__' in globals() and __file__!='<stdin>' else Path('outputs/experiment_DF_20261204_lowlight')
def read(p):
 with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def save(name,rows):
 with (out/name).open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader()
  for row in rows:w.writerow({k:round(float(v),6) if isinstance(v,(float,np.floating)) else v for k,v in row.items()})
def col(rows,k):return np.array([float(r[k]) if r.get(k) not in (None,'') else np.nan for r in rows])
def rms(x):return np.sqrt(np.mean(np.square(x)))
summary=[];traces=[];brightness=[];updates=[];frames=[]
for k,source,end in [('fixed','lowlight','switch'),('parallel','parallel','end')]:
 p=out/source
 meta=json.loads((p/'run.json').read_text())
 
 rows=read(p/'telemetry.csv');samples=[r for r in rows if r['row_type']=='sample']
 print('events',[(r['event'],r['elapsed_s']) for r in rows if r['row_type']=='event'])
 assert all(r['base_online']=='0' and r['lift_direction']=='0' and r['wheel_cmd_left_mm_s']==r['wheel_cmd_right_mm_s']=='' for r in samples)
 obs=read(p/'observation.csv')
 bright=read(p/'brightness.csv') if (p/'brightness.csv').exists() else []
 stamps={it['phase']:it['stamp'] for it in meta['phases']}
 print('sizes',len(samples),len(obs),len(bright),'gaps',max(col(samples,'missed_samples')),max(col(samples,'dropped_events')))
 
 assert meta['complete']==(k=='parallel') and meta['after']['control']=='free' and not any(meta['after']['enabled']) and not meta['after']['pending'] and meta['after']['static']==meta['initial'] and meta['after']['live'] and meta['after']['sync']=='off'
 assert len(set(r['frame'] for r in bright))==len(bright)
 assert len(samples)>0 and max(col(samples,'missed_samples'))==max(col(samples,'dropped_events'))==0
 assert all(r['base_mode']=='manual' and r['vision_mode']=='follow' and r['target']=='face' for r in samples)
 if k=='fixed':
  assert rows[-1]['event']=='recording_end' and meta['interrupted']=='RuntimeError' and 'switch' not in stamps
  stamps['switch']=float(rows[-1]['monotonic_s'])
 low,high=stamps[k],stamps[end]
 ss=[r for r in samples if low<=float(r['monotonic_s'])<high]
 assert all(r['sync_mode']==('parallel' if k=='parallel' else 'off') and all(r[j]=='1' for j in ('lamp_pan_enabled','lamp_tilt_enabled','camera_pan_enabled','camera_tilt_enabled')) for r in ss)
 t=col(ss,'monotonic_s')-low
 x=col(ss,'camera_pan_cmd_deg');u=col(ss,'lamp_pan_cmd_deg')
 y=-col(ss,'camera_tilt_cmd_deg');v=col(ss,'beam_est_elevation_deg')
 e=np.abs(x-u)
 assert np.all(np.isfinite(x+u+y+v))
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
 stat=dict(mode=k,duration_s=high-low,samples=len(ss),camera_pan_min=x.min(),camera_pan_max=x.max(),lamp_pan_min=u.min(),lamp_pan_max=u.max(),cam_steps=len(changes),pan_rms_deg=rms(e),pan_gap_median_deg=np.median(e),pan_gap_p95_deg=np.percentile(e,95),pan_gap_peak_deg=max(e),within_one_count=int(sum(e<=1)),within_one_pct=100*np.mean(e<=1),cross_check_rms_deg=other_rms,estimated_elevation_deg=y[0],camera_el_span_deg=np.ptp(y),elevation_rms_deg=rms(y-v),face_frames=len(hits),unique_frames=len(f),face_rate_pct=100*len(hits)/len(f),median_image_error_px=np.median(np.hypot(dx,dy)),matched_gray_frames=len(g),face_gray_mean=g.mean(),face_gray_sd=g.std(ddof=1),face_gray_cv_pct=100*g.std(ddof=1)/g.mean(),face_median_cv_pct=100*md.std(ddof=1)/md.mean())
 bytime=sorted(f.values(),key=lambda r:float(r['capture_s']))
 for r in bytime:
  tt=float(r['capture_s'])-low
  frames.append(dict(mode=k,phase_s=tt,frame_seq=r['frame_seq'],one_face=int(int(r['frame_seq']) in hits)))
 for cut in (30,):
  a=[r for r in frames if r['mode']==k and r['phase_s']<cut]
  stat['first30_frames']=len(a)
  stat['first30_hits']=sum(r['one_face'] for r in a)
  stat['first30_rate_pct']=100*stat['first30_hits']/len(a)
  stat['first30_pan_rms_deg']=rms(e[t<cut])
 visible=np.array([r['faces']=='1' and bool(r['box_left_px']) for r in ss])
 stat['pan_rms_when_face_deg']=rms(e[visible])
 stat['within_one_when_face_pct']=100*np.mean(e[visible]<=1)
 stat['last_face_time_s']=max(float(r['capture_s'])-low for r in hits.values())
 summary.append(stat)
 print(k,' '.join(str(key)+'='+str(round(float(val),4)) for key,val in stat.items() if key!='mode'))
save('detection_timeline.csv',frames);save('F_summary.csv',summary);save('pan.csv',traces);save('matched_brightness.csv',brightness);save('steps.csv',updates)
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

 txt(40,38,tr('移动照明机器人     /     2026.12.04     /     单人实测','MOBILE LIGHTING ROBOT     /     04 DEC 2026     /     SINGLE SUBJECT'),15,teal,650)
 txt(40,84,tr('关灯环境下的人脸检测与灯光跟随','Face detection and lamp tracking with room lights off'),32,ink,700)
 txt(40,128,tr('D    正面站立时，站位区内检出的帧数','D    Stationary subject · frames detected in the standing zone'),21,ink,650)
 for j,k in enumerate(conditions):
  x=40+380*j
  rect(x,144,360,123,'#f1f5f8',10)
  txt(x+16,171,tr(['房间灯开 · 灯带关','双灯都关','只开 LED 灯带'][j],['Room light only','Both lights off','LED strip only'][j]),17,ink,600)
  for m,zh,en,c,yy in [('person','人体','Body',blue,207),('face','人脸','Face',teal,241)]:
   d=next(r for r in drows if r['condition']==k and r['detector']==m and r['window']=='full')
   txt(x+16,yy,tr(zh,en),15,muted)
   rect(x+69,yy-12,172,10,'#d7e1e9',5)
   if d['position_rate_pct']>0:rect(x+69,yy-12,1.72*d['position_rate_pct'],10,c,5)
   txt(x+340,yy,f"{d['reliable_at_position']} / {d['n']}",18,c,650,'end')

 led_d=next(r for r in drows if r['window']=='full' and r['condition']=='led' and r['detector']=='person')
 txt(40,294,tr(f"只开灯带时，{led_d['multiple_reliable']} 帧还出现了额外的人体框。检出率按站位统计，不代表识别准确率。",f"With the LED alone, {led_d['multiple_reliable']} frames also contained extra body boxes. Zone hits do not measure accuracy."),16,muted)
 seg(40,315,1160,315)
 txt(40,354,tr('F    只开灯带，单侧往返','F    One-sided walk · LED strip only'),22,ink,650)
 for xx,cc,zz,ee in [(624,blue,'相机指令','Camera'),(775,amber,'灯光指令','Lamp'),(911,teal,'检出脸','Face'),(1038,'#cbd4da','未检出','No face')]:
  rect(xx,340,24,10,cc,2);txt(xx+33,351,tr(zz,ee),15,muted)
 for j,s in enumerate(summary):
  k=s['mode'];left=40+j*570;gx=left+43;gy=423;gw=480;gh=128
  txt(left,397,tr(['固定灯','平行联动'][j],['Fixed lamp','Parallel tracking'][j]),20,ink,650)
  txt(left+523,397,tr("水平指令差 RMS  ","Pan difference RMS  ")+f"{s['pan_rms_deg']:.2f}°",18,ink,600,'end')
  def xt(t):return gx+gw*t/40
  def yt(y):return gy+gh-gh*y/24
  for v in [0,8,16,24]:
   seg(gx,yt(v),gx+gw,yt(v));txt(gx-9,yt(v)+5,str(v)+'°',14,muted,400,'end')
  tt=[r for r in traces if r['mode']==k]
  for key,c,width,dash in [('camera_pan_deg',blue,5,'none'),('lamp_pan_deg',amber,2.8,'7 4' if j else 'none')]:
   points=' '.join(f"{xt(r['phase_s']):.1f},{yt(r[key]):.1f}" for r in tt)
   a.append(f'<polyline points="{points}" fill="none" stroke="{c}" stroke-width="{width}" stroke-dasharray="{dash}" stroke-linejoin="round"/>')
  for val in (0,10,20,30,40):txt(xt(val),580,str(val)+' s',14,muted,400,'middle')
  ff=[r for r in frames if r['mode']==k]
  for i,r in enumerate(ff):
   xx=xt(r['phase_s']);xend=xt(ff[i+1]['phase_s'] if i+1<len(ff) else min(r['phase_s']+.17,s['duration_s']))
   rect(round(xx,2),600,round(xend-xx+.15,2),14,teal if r['one_face'] else '#cbd4da')
  txt(gx,647,tr('检出单张人脸','Single face')+f"   {s['face_frames']} / {s['unique_frames']}    ({s['face_rate_pct']:.1f}%)",17,ink,600)
  txt(gx,677,tr('人脸区域平均灰度','Mean face gray')+f"   {s['face_gray_mean']:.1f} / 255     "+tr('变异系数','CV')+f"   {s['face_gray_cv_pct']:.2f}%",16,muted)
 seg(40,705,1160,705)
 txt(40,736,tr('两段各约 39 秒。首次切换时未检出人脸，联动段单独补测。下方色带按去重后的检测帧绘制。','Separate 39 s runs. The first switch stopped on a missed face. Strips show unique detector frames.'),16,muted)
 txt(40,763,tr('曲线代表控制器发出的水平角指令。未测量实际轴角或光斑位置，灰度仅来自检出人脸且匹配到图像的帧。','Curves show pan commands. Shaft angle and beam position were unmeasured. Gray levels use matched face frames only.'),16,muted)
 a.append('</g></svg>')
 (out/('comparison_'+('en' if english else 'zh')+'.svg')).write_text(''.join(a),encoding='utf-8')
chart(False);chart(True)

