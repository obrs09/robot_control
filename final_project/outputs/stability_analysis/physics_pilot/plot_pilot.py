"""Plot finite-element time histories, without implying full-robot contact validation."""
from pathlib import Path
import sys
import json
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from calculate_and_plot import plt

OUT=Path(__file__).resolve().parent
report=json.loads((OUT/'pilot_results.json').read_text(encoding='utf-8'))
colors=['#21764b','#186ab0','#bb7014','#914d9b']
fig,axes=plt.subplots(2,1,figsize=(11.5,8.5),sharex=True)
fig.subplots_adjust(left=.105,right=.97,bottom=.13,top=.78,hspace=.28)
fig.suptitle('D 组：柔性杆瞬态动力学仿真',x=.105,y=.97,ha='left',fontsize=21,fontweight='bold')
fig.text(.105,.914,'1.80 m 杆 · Φ30 × 1.5 mm 铝管 · 灯 1.42 kg · 云台 0.70 kg\n'
         '直线匀减速刹停：0–0.5 s 制动，之后底盘保持停止；含杆自重和顶部载荷的几何刚度影响。',
         va='top',fontsize=11.5,linespacing=1.7,color='#394653')
for run,color in zip(report['runs'],colors):
    data=np.genfromtxt(OUT/run['trajectory_file'],names=True,delimiter=',')
    label=f"{run['speed_mps']:.2f} m/s"
    for ax,key in zip(axes,['tip_relative_x_mm','tip_relative_angle_deg']):
        ax.plot(data['time_sec'][::4],data[key][::4],color=color,lw=1.4,label=label)
axes[0].set_ylabel('灯头新增侧移 (mm)')
axes[1].set_ylabel('杆端 / 相机新增摆角 (°)')
axes[1].set_xlabel('时间 (s)')
axes[1].axhspan(-.1,.1,color='#8e959c',alpha=.08,zorder=0)
axes[1].axhline(.1,color='#777777',lw=.8,ls='--')
axes[1].axhline(-.1,color='#777777',lw=.8,ls='--')
axes[1].text(7.85,.11,'±0.1° 参考',ha='right',va='bottom',fontsize=10,color='#59636e')
for ax in axes:
    ax.axvspan(0,.5,color='#e4e9ee',alpha=.65,zorder=0)
    ax.axvline(.5,color='#65717c',ls=':',lw=1)
    ax.axhline(0,color='#98a2ad',lw=.7)
    ax.set_xlim(0,8);ax.grid(alpha=.17);ax.set_axisbelow(True)
axes[0].text(.56,axes[0].get_ylim()[1]*.88,'底盘停止，杆继续振动',fontsize=11,color='#394653',va='top')
handles,labels=axes[0].get_legend_handles_labels()
fig.legend(handles,labels,loc='upper left',bbox_to_anchor=(.095,.837),ncol=4,frameon=False,fontsize=12)
fig.text(.105,.059,'32 个梁单元；时间步长 0.5 ms；刚度比例 0.5、阻尼比 0.02。曲线来自数值积分，均相对静态平衡位置。',fontsize=10,color='#394653')
fig.text(.105,.027,'这是规定底盘运动下的结构仿真；未包含轮地接触、底盘俯仰、过坎、关节间隙或主动防抖，不能据此判定整机不会倾倒。',fontsize=10,color='#65717c')
fig.savefig(OUT/'D_finite_element_transient.png',dpi=180)
fig.savefig(OUT/'D_finite_element_transient.svg')
plt.close(fig)
print('Saved finite-element transient time-history figure.')
