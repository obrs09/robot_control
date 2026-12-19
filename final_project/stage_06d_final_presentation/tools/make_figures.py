"""Vector diagrams and scientific plots for the report; Agg never opens a window."""
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyBboxPatch, Arc, Polygon
import numpy as np

STAGE = Path(__file__).resolve().parents[1]
ROOT = STAGE.parent
OUT = STAGE/'report/figures'
DATA = ROOT/'stage_06c_tracking_optimization/artifacts/validation'
BLUE, ORANGE, INK, LIGHT, GRAY = '#197d9f', '#c2762b', '#24394b', '#edf4f7', '#687c87'
plt.rcParams.update({'font.family':'DejaVu Sans', 'font.size':10, 'pdf.fonttype':42,
                     'savefig.facecolor':'white', 'axes.spines.top':False, 'axes.spines.right':False})


def save(fig, name):
    fig.savefig(OUT/(name+'.pdf'), bbox_inches='tight', pad_inches=.08)
    fig.savefig(OUT/(name+'.png'), dpi=160, bbox_inches='tight', pad_inches=.08)
    plt.close(fig)


def box(ax, x, y, w, h, text, color=BLUE, fs=10):
    ax.add_patch(FancyBboxPatch((x,y), w,h,boxstyle='round,pad=.025,rounding_size=.08',
        facecolor=LIGHT, edgecolor=color, linewidth=1.2))
    ax.text(x+w/2,y+h/2,text,ha='center',va='center',fontsize=fs,color=INK)


def arrow(ax, a, b, color=GRAY, **kwargs):
    ax.annotate('',xy=b,xytext=a,arrowprops=dict(arrowstyle='->',color=color,lw=1.3,**kwargs))


def architecture():
    fig,ax=plt.subplots(figsize=(10.8,5.8)); ax.set(xlim=(0,12.2),ylim=(0,6.1)); ax.axis('off')
    for x,text in ((1.2,'SENSORS / STATE'),(4.25,'TARGET ESTIMATION'),(7.5,'DECISIONS'),(10.7,'ACTUATION')):
        ax.text(x,5.85,text,ha='center',fontsize=10,fontweight='bold',color=INK)
    box(ax,.2,4.5,2,.75,'Camera + intrinsics\n640 × 480, 10 Hz')
    box(ax,3.15,4.5,2.2,.75,'AprilTag + PnP\nImage-time pose')
    box(ax,6.2,4.5,2.6,.75,'Tag map + front arc\nNavfn A* + RPP')
    box(ax,9.5,4.5,2.3,.75,'Velocity selector\n+ obstacle guard')
    arrow(ax,(2.2,4.875),(3.1,4.875)); arrow(ax,(5.35,4.875),(6.15,4.875)); arrow(ax,(8.8,4.875),(9.45,4.875))
    box(ax,.2,2.9,2,.75,'LiDAR scan\n360°, 15 Hz')
    arrow(ax,(1.2,3.65),(1.2,4.1)); arrow(ax,(1.2,4.1),(7.5,4.1)); arrow(ax,(7.5,4.1),(7.5,4.45))
    ax.text(3.6,4.16,'Costmap obstacles',ha='center',fontsize=9,color=GRAY)
    box(ax,3.15,2.9,2.2,.75,'Lighting point\nTag-plane offset')
    arrow(ax,(4.25,4.5),(4.25,3.7))
    box(ax,6.2,2.9,2.6,.75,'Look-at IK\n+ measured-motion lead')
    box(ax,9.5,2.9,2.3,.75,'Mast manager\nLift / pan / tilt')
    arrow(ax,(5.35,3.275),(6.15,3.275)); arrow(ax,(8.8,3.275),(9.45,3.275))
    box(ax,.2,1.25,2,.75,'Odometry + joints\nTime-stamped TF')
    box(ax,3.15,1.25,2.2,.75,'Beam geometry\nActual ray + footprint')
    arrow(ax,(4.25,2.9),(4.25,2.05)); arrow(ax,(2.2,1.625),(3.1,1.625))
    arrow(ax,(1.2,2.0),(1.2,2.45)); arrow(ax,(1.2,2.45),(7.5,2.45)); arrow(ax,(7.5,2.45),(7.5,2.85))
    ax.text(4.3,2.51,'Measured base and lift velocity',ha='center',fontsize=9,color=GRAY)
    box(ax,6.2,1.25,5.6,.75,'Gazebo server: base + mast + rendered sensors\nNo Gazebo GUI or RViz in background tests',fs=10)
    arrow(ax,(10.65,2.9),(10.65,2.05));
    arrow(ax,(11.85,4.87),(12,4.87)); arrow(ax,(12,4.87),(12,1.625)); arrow(ax,(12,1.625),(11.85,1.625))
    ax.text(6,.35,'Independent evaluation: Gazebo truth + same-time joint TF → error logs\nTruth is not supplied to target estimation, navigation or lamp commands.',ha='center',color=GRAY,fontsize=10)
    save(fig,'architecture')


def robot():
    fig,ax=plt.subplots(figsize=(9.2,5.1)); ax.set(xlim=(-.35,5.6),ylim=(-.25,3.05),aspect='equal'); ax.axis('off')
    ax.plot([-.3,5.5],[0,0],color=GRAY,lw=1)
    ax.add_patch(Rectangle((.25,.18),1.3,.42,fc='#c6d9e4',ec=INK,lw=1.4))
    for x in (.52,1.3): ax.add_patch(Circle((x,.18),.2,fc=INK))
    ax.add_patch(Rectangle((.82,.6),.14,.75,fc='#a8becb',ec=INK))
    ax.add_patch(Rectangle((.85,1.15),.08,.75,fc='#d7e5ed',ec=INK))
    ax.add_patch(Circle((.89,1.94),.11,fc=BLUE))
    ax.add_patch(Rectangle((.89,1.88),.48,.18,angle=5,fc=ORANGE,ec=INK))
    ax.add_patch(Rectangle((1.18,1.71),.19,.12,fc=INK))
    ax.add_patch(Rectangle((.4,.6),.23,.09,fc=BLUE))
    arrow(ax,(.65,.85),(.65,1.7),color=BLUE); arrow(ax,(.65,1.7),(.65,.85),color=BLUE)
    ax.text(-.22,1.26,'Lift\n0–0.35 m',fontsize=10,color=INK)
    ax.text(.4,-.22,'Differential-drive base',fontsize=10,color=INK)
    ax.annotate('LiDAR',xy=(.51,.69),xytext=(-.2,.85),fontsize=10,arrowprops=dict(arrowstyle='-',color=GRAY))
    ax.annotate('Pan + tilt axes',xy=(.89,1.94),xytext=(-.2,2.7),fontsize=10,arrowprops=dict(arrowstyle='-',color=GRAY))
    ax.annotate('Camera',xy=(1.27,1.77),xytext=(1.6,1.15),fontsize=10,arrowprops=dict(arrowstyle='-',color=GRAY))
    ax.annotate('Lamp / +X light axis',xy=(1.3,2.0),xytext=(1.7,2.8),fontsize=10,arrowprops=dict(arrowstyle='-',color=GRAY))
    ax.add_patch(Polygon([(4.25,.65),(5.25,.85),(5.25,2.8),(4.25,2.6)],fc='#edf1f3',ec=GRAY))
    ax.add_patch(Rectangle((4.5,1.65),.4,.4,fc='white',ec=INK,lw=3))
    # Schematic mark, deliberately not a decodable AprilTag texture.
    for xx,yy in ((4.54,1.69),(4.72,1.69),(4.63,1.78),(4.54,1.87),(4.72,1.96)):
        ax.add_patch(Rectangle((xx,yy),.09,.09,fc=INK))
    ax.scatter([4.97],[2.2],marker='*',s=135,color=BLUE,zorder=5)
    ax.scatter([4.91],[2.08],marker='o',s=35,color=ORANGE,zorder=5)
    ax.plot([1.37,4.91],[2.,2.08],color=ORANGE,lw=2,label='Actual optical axis')
    ax.plot([1.37,4.97],[2.,2.2],color=BLUE,ls='--',lw=1.2)
    ax.text(3.1,2.5,'Desired lighting point',fontsize=10,color=BLUE)
    ax.text(3.15,1.66,'Actual hit',fontsize=10,color=ORANGE)
    ax.text(4.35,.4,'Tag plane',fontsize=10,color=INK)
    ax.text(2.65,.35,'Finite front-side arc only\nSingle stationary tag',fontsize=10,color=GRAY,ha='center')
    ax.text(5.45,-.19,'Schematic, not to scale',ha='right',fontsize=8,color=GRAY)
    save(fig,'robot')


def flow():
    fig,ax=plt.subplots(figsize=(10,5.5)); ax.set(xlim=(0,12),ylim=(0,6)); ax.axis('off')
    box(ax,.2,4.5,2.7,.8,'Idle / acquire target\nFresh sensors + auto aim')
    box(ax,4.4,4.5,3,.8,'Validate orbit request\nFinite arc in front region')
    box(ax,8.7,4.5,3,.8,'Plan collision-free path\nConstrain to visible side')
    arrow(ax,(2.9,4.9),(4.35,4.9)); ax.text(3.65,5.04,'Start',ha='center',fontsize=9)
    arrow(ax,(7.4,4.9),(8.65,4.9)); ax.text(8.02,5.04,'Valid',ha='center',fontsize=9)
    box(ax,8.7,2.65,3,.8,'Follow path + replan\nLamp tracks offset point')
    arrow(ax,(10.2,4.5),(10.2,3.5))
    box(ax,4.4,2.55,3,1,'Endpoint reached\nBase stopped\nLamp holds aim')
    arrow(ax,(8.7,3.05),(7.45,3.05)); ax.text(8.05,3.19,'Complete',ha='center',fontsize=9)
    box(ax,.2,.65,3.4,1.0,'Stop / hold / invalidate\nExplicit reset or new request\nNo automatic motion restart',color=ORANGE)
    arrow(ax,(4.4,4.7),(3.95,4.7),color=ORANGE)
    ax.plot([3.95,3.95],[4.7,1.9],color=ORANGE,lw=1.3)
    arrow(ax,(3.95,1.9),(3.4,1.65),color=ORANGE)
    ax.text(3.8,3.2,'Invalid / unavailable',rotation=90,ha='right',va='center',fontsize=8,color=ORANGE)
    arrow(ax,(10.2,2.65),(10.2,1.15),color=ORANGE); arrow(ax,(10.2,1.15),(3.65,1.15),color=ORANGE)
    ax.text(7,1.35,'Lost target / stale scan / blocked path / takeover / stop',ha='center',fontsize=8,color=ORANGE)
    arrow(ax,(1.9,1.65),(1.9,4.45),color=GRAY)
    ax.text(1.75,2.8,'Explicit recovery',rotation=90,ha='right',va='center',fontsize=9,color=GRAY)
    ax.text(6,.05,'The obstacle guard gates the final base command on every cycle.',ha='center',fontsize=10,color=INK)
    save(fig,'flow')


def accuracy():
    result=json.loads((STAGE/'output/results.json').read_text())['stage6c']
    fig,axes=plt.subplots(1,2,figsize=(9.5,3.7),layout='constrained')
    for ax,scenario,title in zip(axes,('orbit_lift','static_lift'),('Orbit + obstacle + lift','Stationary lift')):
        cc=result['comparisons'][scenario]
        for j,mode in enumerate(('baseline','optimized')):
            value=100*cc[mode]['mean_run_rms_m']
            ax.bar(j,value,color=(ORANGE,BLUE)[j],width=.55)
            ax.text(j,value+.06*100*cc['baseline']['mean_run_rms_m'],f'{value:.2f}',ha='center',fontsize=11)
            vals=[r['rms_cm'] for r in result['per_run'] if r['scenario']==scenario and r['mode']==mode]
            ax.scatter([j-.07,j+.07],vals,color=INK,s=18,zorder=3)
        ax.set_xticks([0,1],['Baseline','Optimized']); ax.set_ylabel('Spot RMS error (cm)')
        ax.set_ylim(0,100*cc['baseline']['mean_run_rms_m']*1.3); ax.set_title(title)
        ax.grid(axis='y',alpha=.2); ax.set_axisbelow(True)
    save(fig,'accuracy')


def rows(name):
    with (DATA/name/'samples.csv').open() as f: return list(csv.DictReader(f))


def histories():
    fig,axes=plt.subplots(2,1,figsize=(9.5,4.8),sharex=True,layout='constrained')
    for mode,color in (('baseline',ORANGE),('optimized',BLUE)):
        data=[r for r in rows(mode+'_orbit_lift_r1') if r['phase'] in ('navigation','injected') and r['spot_error_m']]
        t=np.array([float(r['sim']) for r in data]); t-=t[0]
        axes[0].plot(t,[100*float(r['spot_error_m']) for r in data],c=color,lw=1.1,label=mode.title())
        axes[1].plot(t,[float(r['lift_joint']) for r in data],c=color,lw=1.2,label=mode.title())
    axes[0].set_ylabel('Spot error (cm)'); axes[0].legend(loc='upper right',ncol=2)
    axes[1].set(ylabel='Lift height (m)',xlabel='Simulation seconds since navigation phase began')
    for ax in axes: ax.grid(alpha=.2)
    save(fig,'histories')


def navigation():
    fig,axes=plt.subplots(1,2,figsize=(9.5,4.4),layout='constrained')
    for ax,repeat in zip(axes,(1,2)):
        for mode,color in (('baseline',ORANGE),('optimized',BLUE)):
            data=[r for r in rows(f'{mode}_orbit_lift_r{repeat}') if r['phase'] in ('navigation','injected') and r['x'] and r['y']]
            ax.plot([float(r['x']) for r in data],[float(r['y']) for r in data],c=color,lw=1.5,label=mode.title())
            ax.scatter([float(data[0]['x'])],[float(data[0]['y'])],color=color,s=22,marker='o')
            ax.scatter([float(data[-1]['x'])],[float(data[-1]['y'])],color=color,s=32,marker='x')
        ax.add_patch(Rectangle((.85,-1.55),.3,.3,fc='#b69782',ec=GRAY,label='Obstacle'))
        ax.scatter([3],[-1.4],marker='*',s=90,c=INK,label='Tag center')
        theta=np.linspace(-math.radians(40),math.radians(40),100)
        ax.plot(3-2*np.cos(theta),-1.4-2*np.sin(theta),c=GRAY,ls=':',lw=1,label='Nominal 2 m arc')
        ax.set(title=f'Repeat {repeat}',xlabel='World X (m)',ylabel='World Y (m)',aspect='equal')
        ax.grid(alpha=.2); ax.legend(fontsize=8,loc='upper right')
    save(fig,'navigation')


if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    for draw in (architecture,robot,flow,accuracy,histories,navigation): draw()
    print('Generated six vector figures and PNG previews without opening windows.')
