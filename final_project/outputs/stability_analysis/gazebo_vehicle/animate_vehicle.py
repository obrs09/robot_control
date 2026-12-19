from pathlib import Path
import sys,json
import numpy as np
from scipy.spatial.transform import Rotation as R
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from calculate_and_plot import plt
from matplotlib.animation import FuncAnimation,PillowWriter
from matplotlib.collections import LineCollection
HERE=Path(__file__).resolve().parent
OUT=HERE/'animation'
params=json.loads((HERE/'vehicle_cases.json').read_text())
data={c:np.loadtxt(OUT/(c+'.csv.motion'),delimiter=',') for c in params}
fig,axes=plt.subplots(2,2,figsize=(10,10))
fig.subplots_adjust(top=.88,bottom=.08,hspace=.20,wspace=.13)
fig.suptitle('Gazebo 整车过坎｜A–D 同步回放',fontsize=20,y=.97)
fig.text(.08,.925,'真实比例 · 1/4 速度慢放 · 小窗放大灯头区域（位移未夸大）',fontsize=11)
fig.text(.08,.035,'根据 Gazebo 记录的车身、六段弹性杆、灯与轮子的姿态重建；云台固定，材料参数未按实物校准。',fontsize=9)
collections={};insets={}
def project(p):return np.column_stack((.85*p[:,1]+.42*p[:,0],p[:,2]-.15*p[:,0]))
def transform(p,pose):return R.from_euler('xyz',pose[3:]).apply(p)+pose[:3]
def box(pose,size):
    v=np.array([[x,y,z] for x in [-.5,.5] for y in [-.5,.5] for z in [-.5,.5]])*size
    v=transform(v,pose)
    return [v[[i,j]] for i in range(8) for j in range(i+1,8) if bin(i^j).count('1')==1]
for ax,c in zip(axes.flat,params):
    p=params[c];ax.set(xlim=(-.48,.48),ylim=(-.04,2.36));ax.set_aspect('equal');ax.axis('off')
    ax.set_title(f"{c}｜杆 {p['length']:.1f} m · 灯 {p['lamp_mass']:.2f} kg",fontsize=12)
    lc=LineCollection([],linewidths=1.7);ax.add_collection(lc);collections[c]=lc
    ins=ax.inset_axes([1.02,.53,.85,.39]);ins.set_aspect('equal');ins.set_title('灯头局部放大',fontsize=8);ins.tick_params(labelsize=6);ins.grid(alpha=.2)
    il=LineCollection([],linewidths=1.5);ins.add_collection(il);insets[c]=(ins,il)
    ax.plot([-.45,.45],[0,0],color='#777',lw=1)
clock=fig.text(.5,.89,'',ha='center',fontsize=11)
frames=np.arange(22.3,25.3,1/48)
def update(t):
    clock.set_text(f'开始行驶后 {t-20:.2f} s')
    for c in params:
        a=data[c];idx=np.argmin(abs(a[:,0]-t));pose=a[idx,1:].reshape(13,6).copy();p=params[c]
        origin=pose[0,:2].copy();pose[:,:2]-=origin
        lines=[];colors=[]
        def add(ls,color):lines.extend(ls);colors.extend([color]*len(ls))
        add(box(pose[0],[.5,.36,.16]),'#346795')
        add(box(pose[1],p['lamp_dims']),'#c38a13');add(box(pose[2],[.025,.04,.025]),'#ca3931')
        for j in range(6):
            end=transform(np.array([[0,0,0],[0,0,p['length']/6]]),pose[7+j]);add([end],'#53616d')
        for j in range(3,7):
            theta=np.linspace(0,2*np.pi,30);r=.12 if j<5 else .04
            pts=np.column_stack((r*np.cos(theta),np.zeros(len(theta)),r*np.sin(theta)))
            add([transform(pts,pose[j])],'#242c36')
        bump=np.array([.45-origin[0],.23-origin[1],.0025,0,0,0]);add(box(bump,[.04,.12,.005]),'#db3d36')
        projected=[project(l) for l in lines];collections[c].set_segments(projected);collections[c].set_color(colors)
        ins,il=insets[c];il.set_segments(projected);il.set_color(colors)
        center=project(np.array([[.05,0,.3+p['length']+.08]]))[0]
        ins.set_xlim(center[0]-.18,center[0]+.18);ins.set_ylim(center[1]-.18,center[1]+.18)
    return list(collections.values())
anim=FuncAnimation(fig,update,frames=frames,interval=83,blit=False)
if '--preview' not in sys.argv: anim.save(OUT/'ABCD_bump_animation.gif',writer=PillowWriter(fps=12),dpi=105)
update(22.95);fig.savefig(OUT/'preview.png',dpi=140)
print('Animation saved',flush=True)

