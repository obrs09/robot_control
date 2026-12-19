"""Plot only measured FE trajectory peaks, not the earlier closed-form envelope."""
from pathlib import Path
import sys
import json
import math
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from calculate_and_plot import plt
from matplotlib.patches import Circle
from matplotlib.lines import Line2D

OUT=Path(__file__).resolve().parent
record=json.loads((OUT/'results.json').read_text(encoding='utf-8'))
colors=['#21764b','#186ab0','#bb7014','#914d9b']
speeds=[.05,.10,.15,.25]

def draw_circles(ax,rows,budget=None,detail=False):
    lim=1 if detail else 11
    ax.set_aspect('equal',adjustable='box')
    ax.set(xlim=(-lim,lim),ylim=(-lim,lim))
    ax.set_xticks([-1,0,1] if detail else [-10,-5,0,5,10])
    ax.set_yticks([-1,0,1] if detail else [-10,-5,0,5,10])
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

fig,axes=plt.subplots(2,2,figsize=(13,13.5))
fig.subplots_adjust(left=.075,right=.96,bottom=.12,top=.805,wspace=.20,hspace=.43)
fig.suptitle('柔性动力学仿真：A–D 灯头晃动范围',x=.075,y=.978,ha='left',fontsize=22,fontweight='bold')
fig.text(.075,.938,'圆的半径取自仿真轨迹的峰值；四个主图同为 ±11 mm，A–C 另设 ±1 mm 放大图。',fontsize=12.5,color='#394653')
fig.text(.075,.905,'统一条件：0.5 s 直线刹停 · 含重力压缩软化 · 刚度比例 0.5 · 阻尼比 0.02',fontsize=12,color='#53616e')
handles=[Line2D([0],[0],color=c,lw=2,label=f'{s:.2f} m/s') for s,c in zip(speeds,colors)]
handles.append(Line2D([0],[0],color='#666666',lw=1.4,ls=(0,(2,3)),label='0.1° 摆角参考圈'))
fig.legend(handles=handles,loc='upper left',bbox_to_anchor=(.067,.884),ncol=5,frameon=False,fontsize=12,handlelength=2.3,columnspacing=1.8)

plotted=[]
for ax,item in zip(axes.flat,record['cases']):
    case=item['case']
    runs=sorted(item['runs'],key=lambda r:r['speed_mps'])
    assert [r['speed_mps'] for r in runs]==speeds
    rows=[]
    for r in runs:
        # Verify the displayed peak against the saved trajectory, rather than
        # trusting a text label or regenerating it with a static formula.
        trajectory=np.genfromtxt(OUT/r['trajectory_file'],names=True,delimiter=',')
        measured_delta=float(np.max(np.abs(trajectory['tip_relative_x_mm'])))
        measured_angle=float(np.max(np.abs(trajectory['tip_relative_angle_deg'])))
        assert math.isclose(measured_delta,r['peak_tip_displacement_mm'],rel_tol=1e-8)
        assert math.isclose(measured_angle,r['peak_tip_angle_deg'],rel_tol=1e-8)
        rows.append(dict(speed=r['speed_mps'],radius_mm=measured_delta,angle_deg=measured_angle))
    # For this fixed linear braking waveform both peaks scale with speed;
    # this reference is derived from measured simulation outputs as well.
    budget=rows[-1]['radius_mm']*.1/rows[-1]['angle_deg']
    draw_circles(ax,rows,budget)
    ax.set_xlabel('左右侧移 (mm)',fontsize=11)
    ax.set_ylabel('前后侧移 (mm)',fontsize=11)
    ax.set_title(f"{case['id']}  {case['name']}\n"
                 f"杆 {case['length']:.2f} m · Φ{case['diameter']*1000:.0f}×{case['wall']*1000:.1f} mm · 灯 {case['lamp_mass']:.2f} kg",
                 loc='left',fontsize=13,pad=14,linespacing=1.6)
    ax.text(.03,.965,f"0.25 m/s 仿真峰值\n侧移 {rows[-1]['radius_mm']:.3f} mm\n摆角 {rows[-1]['angle_deg']:.3f}°",
            transform=ax.transAxes,ha='left',va='top',fontsize=11,color='#394653',linespacing=1.6,
            bbox=dict(facecolor='white',edgecolor='none',alpha=.94,pad=3),zorder=7)
    if case['id']!='D':
        assert rows[-1]['radius_mm']<1
        inset=ax.inset_axes([.60,.57,.36,.36])
        draw_circles(inset,rows,detail=True)
        inset.set_title('局部放大 ±1 mm',fontsize=10,pad=7)
        for spine in inset.spines.values():
            spine.set_visible(True);spine.set_color('#9ca6af');spine.set_linewidth(.7)
    else:
        for row,color,deg in zip(rows,colors,[140,65,30,7]):
            x=row['radius_mm']*math.cos(math.radians(deg));y=row['radius_mm']*math.sin(math.radians(deg))
            ax.text(x,y,f"{row['speed']:.2f}",ha='center',va='center',fontsize=10,color=color,
                    bbox=dict(facecolor='white',edgecolor='none',pad=1),zorder=6)
    plotted.append(dict(case=case['id'],rows=rows,angle_budget_radius_mm=budget))

fig.text(.075,.073,'每条速度均独立仿真。将单方向侧移峰值按等效圆管横向各向同性展开成圆；不是二维随机轨迹或概率分布。',fontsize=10.5,color='#394653')
fig.text(.075,.046,'圆心为静态平衡位置。32 个梁单元、步长 0.5 ms；灰色圈由同工况的仿真位移 / 摆角峰值比例换算。',fontsize=10,color='#65717c')
fig.text(.075,.022,'规定底盘运动的结构模型，未包含轮地接触、过坎、底盘摇摆和云台间隙；不能据此判断整机不会倾倒。',fontsize=10,color='#65717c')
fig.savefig(OUT/'ABCD_physics_envelopes_2x2.png',dpi=190)
fig.savefig(OUT/'ABCD_physics_envelopes_2x2.svg')
(OUT/'plotted_envelopes.json').write_text(json.dumps(plotted,ensure_ascii=False,indent=2),encoding='utf-8')
assert len(record['cases'])==4
assert all(tuple(ax.get_xlim())==(-11.,11.) and tuple(ax.get_ylim())==(-11.,11.) for ax in axes.flat)
print('Verified all 16 peak radii against CSV histories; saved the 2x2 physical-simulation comparison.')
