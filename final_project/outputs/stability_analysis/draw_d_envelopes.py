"""Top-view displacement envelopes, not probability contours or trajectories."""
from pathlib import Path
import json
import math
import numpy as np
from calculate_and_plot import plt, COMMON
from matplotlib.patches import Circle

OUT=Path(__file__).resolve().parent
record=json.loads((OUT/'results.json').read_text(encoding='utf-8'))
q=next(x for x in record['results'] if x['case']['id']=='D')['conservative']
speeds=[.05,.10,.15,.25]
colors=['#21764b','#186ab0','#bb7014','#914d9b']
rows=[]
for speed in speeds:
    accel=math.hypot(speed/COMMON['stop_time'],speed*speed/COMMON['turn_radius'])
    radius=1000*q['peak_factor']*q['delta_per_a']*accel
    angle=math.degrees(q['peak_factor']*q['theta_per_a']*accel)
    rows.append(dict(speed=speed,radius_mm=radius,angle_deg=angle))
budget_radius=1000*math.radians(.1)*q['delta_per_a']/q['theta_per_a']

fig=plt.figure(figsize=(12,8.8))
ax=fig.add_axes([.075,.17,.62,.66])
note=fig.add_axes([.735,.18,.25,.64]);note.axis('off')
fig.suptitle('D 组：灯头水平晃动范围（俯视）',x=.075,y=.975,ha='left',fontsize=22,fontweight='bold')
fig.text(.075,.905,'1.80 m 高杆 · Φ30 × 1.5 mm 铝管 · 灯 1.42 kg · 云台 0.70 kg\n'
         '只改变速度：均在 0.5 s 内刹停，转弯半径 2 m；取较软、低阻尼假设。',
         fontsize=12,linespacing=1.7,va='top',color='#394653')
ax.set_aspect('equal',adjustable='box')
ax.set(xlim=(-11,11),ylim=(-11,11),xlabel='左右侧移 (mm)',ylabel='前后侧移 (mm)')
ax.set_xticks(np.arange(-10,11,2));ax.set_yticks(np.arange(-10,11,2))
ax.grid(color='#d9dfe4',linewidth=.6,alpha=.65)
ax.axhline(0,color='#98a2ad',linewidth=.8);ax.axvline(0,color='#98a2ad',linewidth=.8)
for row,color in reversed(list(zip(rows,colors))):
    ax.add_patch(Circle((0,0),row['radius_mm'],facecolor=color,alpha=.025,edgecolor='none',zorder=2))
ax.add_patch(Circle((0,0),budget_radius,fill=False,edgecolor='#666666',linestyle=(0,(2,3)),linewidth=1.4,zorder=4))
for row,color in zip(rows,colors):
    ax.add_patch(Circle((0,0),row['radius_mm'],fill=False,edgecolor=color,linewidth=2.1,zorder=5))
    # A label lies directly on each contour, at a different azimuth.
    a=math.radians({.05:135,.10:65,.15:28,.25:8}[row['speed']])
    x,y=row['radius_mm']*math.cos(a),row['radius_mm']*math.sin(a)
    ax.text(x,y,f"{row['speed']:.2f}",ha='center',va='center',fontsize=11,color=color,
            bbox=dict(facecolor='white',edgecolor='none',pad=1.5),zorder=6)
ax.plot(0,0,'+',color='#25313c',ms=11,mew=1.8,zorder=7)
ax.annotate('静态平衡位置',xy=(0,0),xytext=(-8.5,-1.0),fontsize=11,color='#394653',
            arrowprops=dict(arrowstyle='-',color='#65717c',linewidth=.8),va='center',zorder=8)

note.text(0,1,'线上的数字为速度（m/s）',fontsize=12,color='#394653',transform=note.transAxes)
for i,(row,color) in enumerate(zip(rows,colors)):
    y=.89-i*.18
    note.plot([0,.12],[y,y],color=color,lw=2.5,transform=note.transAxes,clip_on=False)
    note.text(.17,y,f"{row['speed']:.2f} m/s",fontsize=15,color=color,weight='bold',va='center',transform=note.transAxes)
    note.text(.17,y-.058,f"侧移半径 ≤ {row['radius_mm']:.2f} mm",fontsize=12,transform=note.transAxes,color='#25313c')
    note.text(.17,y-.106,f"对应新增摆角约 {row['angle_deg']:.3f}°",fontsize=10.5,transform=note.transAxes,color='#53616e')
note.plot([0,.12],[.105,.105],color='#666666',linestyle=(0,(2,3)),lw=1.4,transform=note.transAxes)
note.text(.17,.105,'0.1° 摆角参考圈',fontsize=11,va='center',transform=note.transAxes,color='#394653')
note.text(.17,.055,f'对应侧移半径 {budget_radius:.2f} mm',fontsize=10.5,transform=note.transAxes,color='#53616e')

fig.text(.075,.075,'圆内表示受力方向未知时的位置包络，不表示概率；单次起停通常沿某个方向往复，不会沿圆周转圈。',fontsize=11,color='#394653')
fig.text(.075,.035,'中心已扣除重力静态偏斜。均匀等效圆管、小变形；刚度比例 0.5、阻尼比 0.02。未计过坎、底盘摇摆和云台间隙。',fontsize=10,color='#65717c')
fig.savefig(OUT/'case_D_envelopes.png',dpi=180)
fig.savefig(OUT/'case_D_envelopes.svg')
(OUT/'case_D_envelopes.json').write_text(json.dumps(dict(rows=rows,angle_budget_radius_mm=budget_radius),ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(rows,ensure_ascii=False))
