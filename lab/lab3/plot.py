"""Lab 3 plots: python plot.py [--root PATH] [--figure F2 F3] [--dt 0.05].

Requires numpy and matplotlib. Loads only trusted, locally recorded NPY files
because the original logger uses NumPy object arrays (allow_pickle=True).
Time is reconstructed from logged samples, NOT measured elapsed time.
"""
from pathlib import Path
import argparse
import csv
import json
import re
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle

GOALS = {
    'F2': np.array([(0, 0, 0), (1, .5, 90), (-1, .5, 180),
                    (-1, -.5, 270), (1, -.5, 0)], dtype=float),
    'F3': np.array([(0, 0, 0), (0, 5, 0), (0, 0, 0), (4, 4, 0),
                    (0, 0, 0), (5, 0, 0), (0, 0, 0), (4, -4, 0),
                    (0, 0, 0), (0, -5, 180), (0, 0, 0), (-4, -4, 180),
                    (0, 0, 0), (-5, 0, 180), (0, 0, 0), (-4, 4, 180)], dtype=float),
}
COLORS = ['#0072B2', '#D55E00', '#009E73', '#CC79A7',
          '#E69F00', '#56B4E9', '#8B5A2B', '#595959']
GAIN_RE = re.compile(r'k_rho_([\d.]+)_k_beta_(-?[\d.]+)_k_alpha_([\d.]+)_data_')


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def load_run(path, group, dt):
    data = np.asarray(np.load(path, allow_pickle=True), dtype=float)
    if data.ndim != 2 or data.shape[0] != 9 or not data.shape[1]:
        raise ValueError(f'{path}: expected a nonempty 9 x N array')
    if not np.isfinite(data).all():
        raise ValueError(f'{path}: nonfinite samples')
    ids = data[8].astype(int)
    if not np.array_equal(ids, data[8]) or (np.diff(ids) < 0).any():
        raise ValueError(f'{path}: goal indices must be ordered integers')
    if ids.min() < 0 or ids.max() >= len(GOALS[group]):
        raise ValueError(f'{path}: unknown goal index')
    match = GAIN_RE.search(path.name)
    if not match:
        raise ValueError(f'{path}: cannot read gains from filename')
    kr, kb, ka = map(float, match.groups())
    run = dict(path=path, group=group, data=data, ids=ids,
               kr=kr, ka=ka, kb=kb, dt=dt)
    rows = []
    for goal in np.unique(ids):
        ix = np.flatnonzero(ids == goal)
        # The first sample under the next goal is an arrival proxy for this one.
        # The actual successful transition sample is omitted by the logger.
        sample = ix[-1] + 1 if ix[-1] + 1 < len(ids) else ix[-1]
        gx, gy, gd = GOALS[group][goal]
        err = np.hypot(data[0, sample] - gx, data[1, sample] - gy)
        heading = np.degrees(wrap(data[2, sample] - np.radians(gd)))
        rows.append(dict(file=path.name, goal=int(goal), samples=len(ix),
                         duration_est_s=len(ix)*dt,
                         target_x_m=gx, target_y_m=gy, target_heading_deg=gd,
                         reached_x_proxy_m=data[0, sample], reached_y_proxy_m=data[1, sample],
                         reached_heading_proxy_deg=np.degrees(data[2, sample]),
                         position_error_proxy_m=err, heading_error_proxy_deg=heading,
                         endpoint_source='next_goal_first_sample' if sample > ix[-1]
                                         else 'last_pre_success_sample'))
    task = ids > 0
    if not task.any():
        raise ValueError(f'{path}: no task samples')
    xy = data[:2, task]
    first_task = np.flatnonzero(task)[0]
    task_heading_error = np.abs(wrap(np.radians(GOALS[group][ids[task],2])-data[2,task]))
    path_length = np.hypot(*np.diff(xy, axis=1)).sum()
    row = dict(file=path.name, k_rho=kr, k_alpha=ka, k_beta=kb,
               samples=len(ids), initialization_est_s=np.sum(ids == 0)*dt,
               task_est_s=np.sum(task)*dt, total_est_s=len(ids)*dt,
               task_path_m=path_length,
               first_task_x_m=data[0,first_task], first_task_y_m=data[1,first_task],
               first_task_heading_deg=np.degrees(data[2,first_task]),
               first_task_origin_distance_m=np.hypot(*data[:2,first_task]),
               position_ready_heading_not_ready_est_s=float(np.sum((data[3,task]<.05) & (task_heading_error>=.05))*dt),
               mean_position_error_proxy_m=np.mean([r['position_error_proxy_m'] for r in rows if r['goal']]),
               max_position_error_proxy_m=max(r['position_error_proxy_m'] for r in rows if r['goal']),
               max_heading_error_proxy_deg=max(abs(r['heading_error_proxy_deg']) for r in rows if r['goal']),
               rho_increase_fraction=float(np.mean(np.concatenate([
                   np.diff(data[3, ids == i]) > .0001 for i in np.unique(ids[task])]))),
               task_v_peak_m_s=np.max(np.abs(data[6, task])),
               task_w_peak_rad_s=np.max(np.abs(data[7, task])),
               observed_goal_count=int(len(np.unique(ids[task]))))
    run.update(rows=rows, summary=row)
    return run


def label(run):
    marker = ' *' if run['summary']['first_task_origin_distance_m'] > .06 else ''
    return f"kr={run['kr']:g}, ka={run['ka']:g}, kb={run['kb']:g}{marker}"


def save(fig, path, vector=False):
    fig.savefig(Path(str(path)+'.png'), dpi=180, facecolor='white')
    if vector:
        fig.savefig(Path(str(path)+'.svg'), facecolor='white')
    plt.close(fig)


def draw_trajectory(ax, run, mode='task', compact=False):
    d, ids, group = run['data'], run['ids'], run['group']
    goals = GOALS[group]
    if group == 'F2':
        chosen = [1, 2, 3, 4]
    else:
        chosen = list(range(1, 16, 2)) if mode == 'outbound' else list(range(1, 16))
    for j, goal in enumerate(chosen):
        ix = np.flatnonzero(ids == goal)
        if not len(ix):
            continue
        if ix[-1] + 1 < len(ids):
            ix = np.append(ix, ix[-1] + 1)
        color = COLORS[(goal-1)//2 % 8] if group == 'F3' else COLORS[j]
        is_return = group == 'F3' and goal % 2 == 0
        ax.plot(d[0, ix], d[1, ix], color=color, lw=1.1 if is_return else 1.8,
                ls='--' if is_return else '-', alpha=.55 if is_return else .95)
        # A short arrow along each path conveys actual direction of travel.
        k = max(0, len(ix)//2-3)
        k2 = min(k+6, len(ix)-1)
        ax.annotate('', xy=d[:2, ix[k2]], xytext=d[:2, ix[k]],
                    arrowprops=dict(arrowstyle='->', color=color, lw=1.3))
    marked = [1, 2, 3, 4] if group == 'F2' else list(range(1, 16, 2))
    arrow_len = .15 if group == 'F2' else .55
    for j, g in enumerate(marked):
        x, y, deg = goals[g]
        color = COLORS[j % 8]
        ax.scatter(x, y, s=40 if not compact else 22, facecolor='white',
                   edgecolor=color, lw=1.5, zorder=5)
        ax.annotate('', xy=(x+arrow_len*np.cos(np.radians(deg)),
                            y+arrow_len*np.sin(np.radians(deg))), xytext=(x,y),
                    arrowprops=dict(arrowstyle='->', color=color, lw=1.4))
        if group == 'F2':
            ax.add_patch(Circle((x,y), .05, color=color, alpha=.12))
        if not compact:
            ax.annotate(f'G{j+1}', (x,y), xytext=(7,8), textcoords='offset points',
                        fontsize=9, color=color, weight='bold')
    ax.scatter(0,0,marker='*',s=90 if not compact else 45,color='#202D3A',zorder=6)
    if run['summary']['first_task_origin_distance_m'] > .06:
        k = np.flatnonzero(ids > 0)[0]
        ax.scatter(d[0,k],d[1,k],marker='X',s=70,color='#202D3A',zorder=6)
        if not compact:
            ax.annotate('Actual task start',d[:2,k],xytext=(6,-18),
                        textcoords='offset points',fontsize=8)
    if group == 'F2':
        ax.plot(goals[[0,1,2,3,4],0],goals[[0,1,2,3,4],1],
                ls=':',lw=.8,color='#AAB2BC',zorder=0)
    ax.set_aspect('equal', adjustable='box')
    ax.margins(.16)
    ax.set(xlabel='x (m)',ylabel='y (m)')


def diagnostic(run, output):
    d, ids, dt = run['data'], run['ids'], run['dt']
    keep = ids > 0
    d, ids = d[:,keep], ids[keep]
    t = np.arange(len(ids))*dt
    fig, axes = plt.subplots(3,2,figsize=(13,10),layout='constrained')
    fig.suptitle(f"{run['group']} | {label(run)}",fontsize=17,weight='bold')
    draw_trajectory(axes[0,0],run)
    axes[0,0].set_title('Trajectory and desired headings')
    changes = np.flatnonzero(np.diff(ids))+1
    # Plot segments separately so goal changes / angle wrapping are not spikes.
    spans = np.split(np.arange(len(ids)),changes)
    def segmented(ax, y, color, text, angular=False):
        for n, span in enumerate(spans):
            a = np.array(y[span],copy=True)
            if angular:
                a[np.r_[False,np.abs(np.diff(a)) > 180]] = np.nan
            ax.plot(t[span],a,color=color,lw=1.15,label=text if n == 0 else None)
    segmented(axes[0,1],d[3],COLORS[0],r'$\rho$')
    axes[0,1].axhline(.05,color=COLORS[1],ls='--',lw=1,label='Position tolerance: 0.05 m')
    axes[0,1].set(title='Distance to active goal',ylabel='Distance (m)')
    segmented(axes[1,0],np.degrees(d[4]),COLORS[0],r'$\alpha$',True)
    segmented(axes[1,0],np.degrees(d[5]),COLORS[1],r'$\beta$',True)
    axes[1,0].set(title='Polar angular errors (wrapped)',ylabel='Angle (deg)')
    goal_heading = np.radians(GOALS[run['group']][ids,2])
    he = np.degrees(wrap(goal_heading-d[2]))
    segmented(axes[1,1],he,COLORS[2],r'$\theta_g-\theta$',True)
    for sign in [-1,1]:
        axes[1,1].axhline(sign*np.degrees(.05),color='#86939E',ls='--',lw=.8)
    axes[1,1].set(title='Heading error to active goal',ylabel='Heading error (deg)')
    segmented(axes[2,0],d[6],COLORS[0],'v')
    axes[2,0].set(title='Commanded linear velocity',ylabel='v (m/s)')
    segmented(axes[2,1],d[7],COLORS[1],r'$\omega$')
    axes[2,1].set(title='Commanded angular velocity',ylabel=r'$\omega$ (rad/s)')
    for ax in axes.flat:
        if ax is axes[0,0]:
            continue
        for k in changes:
            ax.axvline(t[k],color='#CBD2D9',lw=.65,ls=':')
        ax.set_xlabel('Estimated logged task time (s)')
        ax.legend(loc='best',fontsize=8)
        ax.set_xlim(t[0],t[-1])
    fig.supxlabel('Time = sample count x dt; initialization excluded; dotted lines = goal changes.',fontsize=9)
    save(fig,output)


def write_csv(path, rows):
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def trajectory_overlay(runs, out):
    """Show every trial together, plus three views colored by each gain.

    Group colors describe associations only: the other gains also vary.
    Off-origin starts remain visible as dashed grey curves in every panel.
    """
    ordered=sorted(runs,key=lambda r:-r['summary']['task_est_s'])
    normal=[r for r in ordered if r['summary']['first_task_origin_distance_m'] <= .06]
    abnormal_count=len(runs)-len(normal)
    best=min(normal,key=lambda r:r['summary']['task_est_s'])
    norm=matplotlib.colors.Normalize(
        min(r['summary']['task_est_s'] for r in normal),
        max(r['summary']['task_est_s'] for r in normal))
    cmap=plt.get_cmap('viridis')

    def base(ax):
        for j,(x,y,deg) in enumerate(GOALS['F2'][1:]):
            ax.add_patch(Circle((x,y),.05,color='#5D6B78',alpha=.09,zorder=0))
            ax.scatter(x,y,s=50,facecolor='white',edgecolor='#253746',lw=1.3,zorder=8)
            ax.annotate(f'G{j+1}',(x,y),xytext=(8,9),textcoords='offset points',
                        weight='bold',fontsize=10,color='#253746')
            ax.annotate('',xy=(x+.12*np.cos(np.radians(deg)),y+.12*np.sin(np.radians(deg))),
                        xytext=(x,y),arrowprops=dict(arrowstyle='->',color='#253746'),zorder=8)
        ax.scatter(0,0,marker='*',s=100,color='#253746',zorder=8)
        ax.set(xlim=(-1.32,1.32),ylim=(-.84,.84),xlabel='x (m)',ylabel='y (m)')
        ax.set_aspect('equal',adjustable='box')

    def curve(ax,r,color,**kwargs):
        d=r['data'][:,r['ids']>0]
        ax.plot(d[0],d[1],color=color,**kwargs)

    def panel(ax,key=None):
        base(ax)
        values=sorted(set(r[key] for r in normal)) if key else []
        palette={v:COLORS[i] for i,v in enumerate(values)}
        for r in ordered:
            if r['summary']['first_task_origin_distance_m'] > .06:
                curve(ax,r,'#88939D',ls='--',lw=1,alpha=.65,zorder=2)
            else:
                color=palette[r[key]] if key else cmap(norm(r['summary']['task_est_s']))
                curve(ax,r,color,lw=1.15,alpha=.65,zorder=3)
        if key:
            handles=[Line2D([0],[0],color=palette[v],lw=2,label=f'{v:g}') for v in values]
            ax.legend(handles=handles,title={'kr':r'$k_\rho$','ka':r'$k_\alpha$','kb':r'$k_\beta$'}[key],
                      loc='upper center',bbox_to_anchor=(.5,-.12),ncols=len(values),fontsize=9)
        else:
            curve(ax,best,'#111827',ls=(0,(6,2)),lw=2.1,alpha=.95,zorder=5)
            ax.legend(handles=[Line2D([0],[0],color='#111827',ls='--',lw=2,
                                      label=f"Fastest normal start: {label(best)}"),
                               Line2D([0],[0],color='#88939D',ls='--',label=f'{abnormal_count} off-origin starts')],
                      loc='upper center',bbox_to_anchor=(.5,-.12),fontsize=8)

    fig,ax=plt.subplots(figsize=(12,7.5),layout='constrained')
    panel(ax)
    ax.set_title(f'F2 | All {len(runs)} recorded trajectories on one axis',fontsize=17,weight='bold')
    sm=matplotlib.cm.ScalarMappable(norm=norm,cmap=cmap)
    fig.colorbar(sm,ax=ax,shrink=.75,pad=.025,label='Estimated four-goal task time (s)')
    fig.supxlabel('Goal 0 excluded | circles: 0.05 m tolerance | grey dashed: different starting pose',fontsize=10)
    save(fig,out/'all_trajectories_overlay',True)

    fig,axes=plt.subplots(2,2,figsize=(16,11),layout='constrained')
    for ax,key,title in zip(axes.flat,[None,'kr','ka','kb'],
                            ['Color by task time (darker = faster)',
                             r'Color by distance gain $k_\rho$',
                             r'Color by heading gain $k_\alpha$',
                             r'Color by final-orientation gain $k_\beta$']):
        panel(ax,key)
        ax.set_title(title,fontsize=13)
    fig.colorbar(sm,ax=axes[0,0],shrink=.75,pad=.02,label='Estimated task time (s)')
    fig.suptitle(f'F2 | The same {len(runs)} paths, compared by performance and gains',fontsize=19,weight='bold')
    fig.supxlabel(f'Grey dashed: {abnormal_count} off-origin starts. Gain-color panels also vary the other gains; use matched comparisons to isolate effects.',fontsize=10)
    save(fig,out/'all_trajectories_by_gain',True)


def comparison(runs, out):
    trajectory_overlay(runs,out)
    ordered=sorted(runs,key=lambda r:r['summary']['task_est_s'])
    best=next(r for r in ordered if r['summary']['first_task_origin_distance_m'] <= .06)
    fig,ax=plt.subplots(figsize=(9,5.5),layout='constrained')
    draw_trajectory(ax,best)
    ax.set_title(f"F2 | Fastest trial starting near origin\n{label(best)}",fontsize=14)
    fig.supxlabel(f"Estimated task time: {best['summary']['task_est_s']:.1f} s | "
                  f"path: {best['summary']['task_path_m']:.2f} m | shaded disks: 0.05 m tolerance",fontsize=9)
    save(fig,out/'best_trajectory',True)
    rows=[r for r in best['rows'] if r['goal']>0]
    fig,axes=plt.subplots(1,2,figsize=(10,4),layout='constrained')
    for ax,key,scale,title,tolerance in [
        (axes[0],'position_error_proxy_m',100,'Position error proxy (cm)',5),
        (axes[1],'heading_error_proxy_deg',1,'Absolute heading error proxy (deg)',np.degrees(.05))]:
        ax.bar([f"G{r['goal']}" for r in rows],[abs(r[key])*scale for r in rows],color=COLORS[:4])
        ax.axhline(tolerance,color='#596773',ls='--',label='Controller tolerance')
        ax.set(ylabel=title,title=title)
        ax.legend(fontsize=8)
    fig.suptitle(f'F2 | Arrival proxies, {label(best)}',fontsize=14,weight='bold')
    fig.supxlabel('G1-G3: first next-goal sample; G4: last pre-success sample. These are not exact stop errors.',fontsize=8)
    save(fig,out/'best_goal_errors',True)
    fig,ax=plt.subplots(figsize=(11,12),layout='constrained')
    y=np.arange(len(ordered))
    ax.barh(y,[r['summary']['task_est_s'] for r in ordered],color=COLORS[0],label='Four-goal task')
    ax.barh(y,[r['summary']['initialization_est_s'] for r in ordered],
            left=[r['summary']['task_est_s'] for r in ordered],color='#CBD5DF',label='Initialization (goal 0)')
    ax.set_yticks(y,[label(r) for r in ordered],fontsize=8)
    ax.invert_yaxis()
    ax.set(xlabel='Estimated logged time (s)',title=f'F2 | All {len(runs)} gain settings, ranked by task time')
    ax.legend(loc='lower right')
    fig.supxlabel('* Task did not start near the origin; compare these runs separately.',fontsize=9)
    save(fig,out/'comparison_time',True)
    fig,ax=plt.subplots(figsize=(10,6),layout='constrained')
    for ka in sorted(set(r['ka'] for r in runs)):
        subset=[r for r in runs if r['ka']==ka]
        ax.scatter([r['summary']['task_est_s'] for r in subset],
                   [r['summary']['task_path_m'] for r in subset],s=65,label=f'ka = {ka:g}')
    for r in ordered[:3]:
        ax.annotate(label(r),(r['summary']['task_est_s'],r['summary']['task_path_m']),
                    xytext=(8,8),textcoords='offset points',fontsize=8)
    ax.set(title='F2 | Task duration versus travelled distance',
           xlabel='Estimated task time (s)',ylabel='Task path length (m)')
    ax.legend(title='Heading gain',fontsize=8)
    save(fig,out/'comparison_tradeoff',True)
    # Only connect settings for which the other two gains match exactly.
    fig,axes=plt.subplots(1,3,figsize=(15,6.2),layout='constrained')
    for ax,key,other in zip(axes,['kr','ka','kb'],[('ka','kb'),('kr','kb'),('kr','ka')]):
        groups={}
        for r in runs:
            if r['summary']['first_task_origin_distance_m'] > .06:
                continue
            groups.setdefault(tuple(r[k] for k in other),[]).append(r)
        for j,(fixed,subset) in enumerate(sorted(groups.items())):
            if len(subset)<2:
                continue
            subset=sorted(subset,key=lambda r:r[key])
            ax.plot([r[key] for r in subset],[r['summary']['task_est_s'] for r in subset],
                    marker='o',ls='-' if j < 8 else '--',ms=4,lw=1,alpha=.8,color=COLORS[j%8],
                    label=', '.join(f'{k}={v:g}' for k,v in zip(other,fixed)))
        ax.set(xlabel={'kr':'k_rho','ka':'k_alpha','kb':'k_beta'}[key],
               ylabel='Estimated task time (s)',title=f"Vary {key}; other gains held fixed")
        if ax.get_legend_handles_labels()[0]:
            ax.legend(loc='upper center',bbox_to_anchor=(.5,-.18),ncols=2,fontsize=6.5)
    fig.suptitle('F2 | Matched gain comparisons',fontsize=15,weight='bold')
    abnormal_count=sum(r['summary']['first_task_origin_distance_m'] > .06 for r in runs)
    fig.supxlabel(f'Other gains held fixed per line; {abnormal_count} off-origin starts excluded; single trials.',fontsize=9)
    save(fig,out/'comparison_gains',True)
    for page,start in enumerate(range(0,len(runs),10),1):
        fig,axes=plt.subplots(5,2,figsize=(12,15),layout='constrained')
        fig.suptitle(f'F2 | Trajectory atlas {page}/{(len(runs)+9)//10}',fontsize=17,weight='bold')
        for ax,r in zip(axes.flat,runs[start:start+10]):
            draw_trajectory(ax,r,compact=True)
            ax.set_xlim(-1.65,1.65); ax.set_ylim(-1.05,1.05)
            s=r['summary']
            ax.set_title(f"{label(r)}\nTask {s['task_est_s']:.1f} s | path {s['task_path_m']:.2f} m",fontsize=10)
        for ax in list(axes.flat)[len(runs[start:start+10]):]:
            ax.set_visible(False)
        save(fig,out/f'trajectory_atlas_{page:02d}')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,default=Path(__file__).resolve().parent)
    p.add_argument('--figure',nargs='+',choices=['F2','F3'],default=['F2','F3'])
    p.add_argument('--dt',type=float,default=.05,help='Nominal control period; not measured time')
    args=p.parse_args()
    if not np.isfinite(args.dt) or args.dt <= 0:
        p.error('--dt must be finite and positive')
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,
        'axes.spines.top':False,'axes.spines.right':False,'axes.grid':True,
        'grid.alpha':.22,'grid.linewidth':.6,'axes.titlepad':10,
        'legend.frameon':False,'svg.fonttype':'none'})
    for group in args.figure:
        paths=sorted((args.root/group).glob('*.npy'))
        if not paths:
            raise FileNotFoundError(f'No NPY recordings in {args.root/group}')
        out=args.root/group/'plots'
        out.mkdir(parents=True,exist_ok=True)
        runs=[load_run(path,group,args.dt) for path in paths]
        write_csv(out/'summary.csv',[r['summary'] for r in runs])
        write_csv(out/'goal_errors.csv',[row for r in runs for row in r['rows']])
        for r in runs:
            diagnostic(r,out/(r['path'].stem+'_dashboard'))
        if group=='F2':
            comparison(runs,out)
        else:
            for r in runs:
                fig,axes=plt.subplots(1,2,figsize=(14,6.5),layout='constrained')
                for ax,mode,title in zip(axes,['outbound','task'],
                                        ['Eight outbound trajectories (Fig. 3)', 'Full recorded task, including returns']):
                    draw_trajectory(ax,r,mode)
                    ax.set_title(title)
                axes[1].legend(handles=[Line2D([0],[0],color=COLORS[0],label='Outbound'),
                                        Line2D([0],[0],color=COLORS[0],ls='--',alpha=.55,label='Return to origin')],loc='upper right')
                fig.suptitle(f'F3 | {label(r)}',fontsize=17,weight='bold')
                save(fig,out/'eight_trajectories',True)
        (out/'metrics.json').write_text(json.dumps([r['summary'] for r in runs],indent=2),encoding='utf-8')
        print(f'{group}: {len(runs)} recordings plotted -> {out}')


if __name__=='__main__':
    main()
