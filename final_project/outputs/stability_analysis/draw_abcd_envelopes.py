"""Four equal-scale top-view sway envelopes with explicitly labelled detail views."""
from pathlib import Path
import json
import math
import numpy as np
from calculate_and_plot import plt
from matplotlib.patches import Circle
from matplotlib.lines import Line2D

OUT=Path(__file__).resolve().parent
record=json.loads((OUT/'results.json').read_text(encoding='utf-8'))
p=record['common']
speeds=[.05,.10,.15,.25]
colors=['#21764b','#186ab0','#bb7014','#914d9b']

def circles(ax, rows, budget=None, detail=False):
    limit=1 if detail else 11
    ax.set_aspect('equal',adjustable='box')
    ax.set(xlim=(-limit,limit),ylim=(-limit,limit))
    ticks=[-1,0,1] if detail else [-10,-5,0,5,10]
    ax.set_xticks(ticks);ax.set_yticks(ticks)
    ax.grid(color='#d9dfe4',linewidth=.6,alpha=.7)
    ax.axhline(0,color='#98a2ad',linewidth=.7)
    ax.axvline(0,color='#98a2ad',linewidth=.7)
    for row,color in reversed(list(zip(rows,colors))):
        ax.add_patch(Circle((0,0),row['radius_mm'],facecolor=color,alpha=.025,edgecolor='none',zorder=2))
    if budget is not None:
        ax.add_patch(Circle((0,0),budget,fill=False,edgecolor='#666666',linestyle=(0,(2,3)),linewidth=1.3,zorder=3))
    for row,color in zip(rows,colors):
        ax.add_patch(Circle((0,0),row['radius_mm'],fill=False,edgecolor=color,linewidth=1.7,zorder=4))
    ax.plot(0,0,'+',color='#25313c',ms=6 if detail else 8,mew=1.1,zorder=5)
    ax.tick_params(labelsize=9 if detail else 11)

fig,axes=plt.subplots(2,2,figsize=(13,13.2))
fig.subplots_adjust(left=.075,right=.96,bottom=.105,top=.805,wspace=.20,hspace=.43)
fig.suptitle('A–D 灯头水平晃动范围对比',x=.075,y=.977,ha='left',fontsize=23,fontweight='bold')
fig.text(.075,.934,'四个主图同尺度：坐标均为 ±11 mm；A–C 右上角另设 ±1 mm 局部放大图。',fontsize=13,color='#394653')
fig.text(.075,.902,'共同工况：0.5 s 刹停 · 转弯半径 2 m · 刚度比例 0.5 · 阻尼比 0.02',fontsize=12,color='#53616e')
handles=[Line2D([0],[0],color=c,lw=2,label=f'{s:.2f} m/s') for s,c in zip(speeds,colors)]
handles.append(Line2D([0],[0],color='#666666',lw=1.4,ls=(0,(2,3)),label='0.1° 摆角参考圈'))
fig.legend(handles=handles,loc='upper left',bbox_to_anchor=(.067,.883),ncol=5,frameon=False,fontsize=12,handlelength=2.3,columnspacing=1.8)

data=[]
for ax,item in zip(axes.flat,record['results']):
    case=item['case'];q=item['conservative'];rows=[]
    for speed in speeds:
        accel=math.hypot(speed/p['stop_time'],speed*speed/p['turn_radius'])
        rows.append(dict(speed=speed,radius_mm=1000*q['peak_factor']*q['delta_per_a']*accel,
                         angle_deg=math.degrees(q['peak_factor']*q['theta_per_a']*accel)))
    budget=1000*math.radians(.1)*q['delta_per_a']/q['theta_per_a']
    circles(ax,rows,budget)
    ax.set_xlabel('左右侧移 (mm)',fontsize=11)
    ax.set_ylabel('前后侧移 (mm)',fontsize=11)
    ax.set_title(f"{case['id']}  {case['name']}\n"
                 f"杆 {case['length']:.2f} m · Φ{case['diameter']*1000:.0f}×{case['wall']*1000:.1f} mm · 灯 {case['lamp_mass']:.2f} kg",
                 loc='left',fontsize=13,pad=14,linespacing=1.6)
    ax.text(.03,.965,f"0.25 m/s 时\n半径 ≤ {rows[-1]['radius_mm']:.3f} mm\n摆角约 {rows[-1]['angle_deg']:.3f}°",
            transform=ax.transAxes,ha='left',va='top',fontsize=11,color='#394653',linespacing=1.6,
            bbox=dict(facecolor='white',edgecolor='none',alpha=.94,pad=3),zorder=7)
    if case['id']!='D':
        inset=ax.inset_axes([.60,.57,.36,.36])
        circles(inset,rows,detail=True)
        inset.set_title('局部放大 ±1 mm',fontsize=10,pad=7)
        inset.patch.set_alpha(1)
        for spine in inset.spines.values():spine.set_visible(True);spine.set_color('#9ca6af');spine.set_linewidth(.7)
    else:
        for row,color,deg in zip(rows,colors,[140,65,30,7]):
            x=row['radius_mm']*math.cos(math.radians(deg));y=row['radius_mm']*math.sin(math.radians(deg))
            ax.text(x,y,f"{row['speed']:.2f}",ha='center',va='center',fontsize=10,color=color,
                    bbox=dict(facecolor='white',edgecolor='none',pad=1),zorder=6)
    data.append(dict(case=case['id'],rows=rows,budget_radius_mm=budget))

fig.text(.075,.052,'圆心为灯头静态平衡位置。圆内是受力方向未知时的位置包络，不是概率，也不是实际绕圈轨迹。',fontsize=11,color='#394653')
fig.text(.075,.025,'均匀等效圆管、小变形模型；已扣除重力静态偏斜，未计过坎、底盘摇摆和云台间隙。灰色参考圈仅画在主图。',fontsize=10,color='#65717c')
fig.savefig(OUT/'ABCD_envelopes_2x2.png',dpi=190)
fig.savefig(OUT/'ABCD_envelopes_2x2.svg')
(OUT/'ABCD_envelopes_2x2.json').write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
assert len(axes.flat)==4
assert all(tuple(ax.get_xlim())==(-11.,11.) and tuple(ax.get_ylim())==(-11.,11.) for ax in axes.flat)
print('Saved 2x2 comparison with equal main axes and labelled A-C detail views.')
