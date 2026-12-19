"""Offline, evidence-based comparison of the fixed Stage 6C validation suite."""
import argparse
import csv
from html import escape
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np


SCENARIOS = ('orbit_lift', 'static_lift')
MODES = ('baseline', 'optimized')
COLORS = {'baseline':'#cb7828', 'optimized':'#147ba5'}
LABELS = {'orbit_lift':'移动、绕障及升降 / Orbit + lift',
          'static_lift':'原地升降 / Stationary lift'}
PHASES = {'orbit_lift':{'navigation','injected'}, 'static_lift':{'lift_up','lift_down'}}


def finite(value):
    try:
        return value is not None and math.isfinite(float(value))
    except (ValueError,TypeError):
        return False


def number(value):
    return float(value) if finite(value) else None


def json_read(path):
    try:
        return json.loads(path.read_text(encoding='utf-8'))
    except (OSError,ValueError):
        return None


def csv_rows(path):
    if not path.exists():
        return []
    with path.open(newline='',encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def weighted(values, weights):
    pairs = [(float(v),float(w)) for v,w in zip(values,weights)
             if finite(v) and finite(w) and float(w)>0.]
    if not pairs:
        return {'count':0,'duration_sec':0.,'mean':None,'rms':None,'p95':None,'max':None}
    values,weights = np.asarray(pairs).T
    order = np.argsort(values)
    cumulative = np.cumsum(weights[order])
    q = min(int(np.searchsorted(cumulative,.95*cumulative[-1])),len(values)-1)
    return {'count':len(values),'duration_sec':float(weights.sum()),
            'mean':float(np.average(values,weights=weights)),
            'rms':float(np.sqrt(np.average(values**2,weights=weights))),
            'p95':float(values[order[q]]),'max':float(values.max())}


def selected_with_weights(rows, phases):
    """Retain only measured phases; never count a hold between movement legs."""
    groups, current = [], []
    for row in rows:
        if row.get('phase') in phases and finite(row.get('sim')):
            current.append(row)
        elif current:
            groups.append(current)
            current = []
    if current:
        groups.append(current)
    selected, weights = [], []
    for group in groups:
        delta = [max(0.,float(b['sim'])-float(a['sim'])) for a,b in zip(group,group[1:])]
        positive = [v for v in delta if v>0.]
        delta += [float(np.median(positive)) if positive else 0.]
        selected.extend(group)
        weights.extend(delta)
    return selected, weights


def trial_metrics(rows, scenario):
    selected, weights = selected_with_weights(rows,PHASES[scenario])
    return {'samples':len(selected),'duration_sec':sum(weights),
            'spot_m':weighted([r.get('spot_error_m') for r in selected],weights),
            'angle_deg':weighted([r.get('beam_deg') for r in selected],weights),
            'linear_speed_mps':weighted([abs(float(r['odom_linear_mps'])) if finite(r.get('odom_linear_mps')) else None for r in selected],weights),
            'command_linear_speed_mps':weighted([abs(float(r['linear_mps'])) if finite(r.get('linear_mps')) else None for r in selected],weights),
            'yaw_speed_rps':weighted([abs(float(r['odom_yaw_rps'])) if finite(r.get('odom_yaw_rps')) else None for r in selected],weights)}


def read_trial(root, name, mode, scenario, repeat=None):
    directory = root/name
    result = json_read(directory/'result.json')
    rows = csv_rows(directory/'samples.csv')
    item = {'name':name,'mode':mode,'scenario':scenario,'repeat':repeat,'complete':isinstance(result,dict),
            'success':False,'headless':False,'cleaned':False,'viewer_free':False,
            'result':result or {},'rows':rows,'metric':None,'request_signature':None}
    if result:
        item.update(success=result.get('success') is True,headless=result.get('headless') is True,
            cleaned=result.get('cleanup_survivors')==[],
            viewer_free=result.get('resources',{}).get('viewer_process_seen') is False
                        and result.get('checks',{}).get('no_viewer_processes') is True)
        item['identity_matches'] = result.get('mode')==mode and result.get('scenario')==scenario and (
            repeat is None or result.get('repeat')==repeat)
        if scenario in SCENARIOS:
            item['metric'] = trial_metrics(rows,scenario)
            case = result.get('case',{})
            if scenario=='orbit_lift':
                item['request_signature'] = {
                    **{k:case.get(k) for k in ('radius','speed','angle','direction','lift')},
                    'lift_requested_duration_sec':result.get('lift_requested_duration_sec'),
                    'lift_actual_duration_sec':result.get('lift_actual_duration_sec')}
            else:
                events = []
                if (directory/'events.jsonl').exists():
                    for line in (directory/'events.jsonl').read_text().splitlines():
                        try:
                            event = json.loads(line)
                            if event.get('type')=='lift_request':
                                events.append({k:event.get(k) for k in ('phase','height','requested_duration_sec','actual_duration_sec')})
                        except ValueError:
                            pass
                item['request_signature'] = {'lift_events':events}
            recorded = result.get('phases',{}).get(scenario,{}).get('spot_m',{}).get('rms')
            recomputed = item['metric']['spot_m']['rms']
            item['recorded_rms_matches_raw'] = finite(recorded) and finite(recomputed) and abs(float(recorded)-float(recomputed))<1e-6
    return item


def requests_match(a,b):
    """Compare requested work and the duration returned by unchanged lift limits."""
    if a.get('scenario')!=b.get('scenario'):
        return False
    x,y = a.get('request_signature'),b.get('request_signature')
    if not x or not y:
        return False
    if a['scenario']=='orbit_lift':
        expected = {'radius':2.,'speed':.15,'angle':50.,'direction':1.,'lift':.25,
                    'lift_requested_duration_sec':4.}
        return all(finite(x.get(k)) and finite(y.get(k)) and abs(float(x[k])-v)<1e-9 and
                   abs(float(y[k])-v)<1e-9 for k,v in expected.items()) and (
                   finite(x.get('lift_actual_duration_sec')) and finite(y.get('lift_actual_duration_sec')) and
                   abs(float(x['lift_actual_duration_sec'])-float(y['lift_actual_duration_sec']))<.05)
    first,second = x.get('lift_events',[]),y.get('lift_events',[])
    if len(first)!=2 or len(second)!=2:
        return False
    for aa,bb,(name,height) in zip(first,second,(('lift_up',.30),('lift_down',.05))):
        if aa.get('phase')!=name or bb.get('phase')!=name:
            return False
        for entry in (aa,bb):
            if not finite(entry.get('height')) or abs(float(entry['height'])-height)>1e-9:
                return False
            if not finite(entry.get('requested_duration_sec')) or abs(float(entry['requested_duration_sec'])-3.)>1e-9:
                return False
        if not finite(aa.get('actual_duration_sec')) or not finite(bb.get('actual_duration_sec')) or abs(float(aa['actual_duration_sec'])-float(bb['actual_duration_sec']))>.05:
            return False
    return True


def mean(values):
    clean = [float(value) for value in values if finite(value)]
    return sum(clean)/len(clean) if clean else None


def ratio(a,b):
    return float(a)/float(b) if finite(a) and finite(b) and abs(float(b))>1e-12 else None


def percent_reduction(baseline,optimized):
    value = ratio(optimized,baseline)
    return 100.*(1.-value) if value is not None else None


def fmt(value,unit='',scale=1.):
    return f'{float(value)*scale:.2f}{unit}' if finite(value) else '—'


def compare(trials):
    comparisons = {}
    for scenario in SCENARIOS:
        selected = [t for t in trials if t['scenario']==scenario]
        groups = {}
        for mode in MODES:
            runs = [t for t in selected if t['mode']==mode and t['metric']]
            groups[mode] = {'runs':len(runs),
                'mean_run_rms_m':mean(t['metric']['spot_m']['rms'] for t in runs),
                'mean_run_p95_m':mean(t['metric']['spot_m']['p95'] for t in runs),
                'worst_peak_m':max((t['metric']['spot_m']['max'] for t in runs if finite(t['metric']['spot_m']['max'])),default=None),
                'mean_run_angle_rms_deg':mean(t['metric']['angle_deg']['rms'] for t in runs),
                'mean_measured_speed_mps':mean(t['metric']['linear_speed_mps']['mean'] for t in runs),
                'mean_duration_sec':mean(t['metric']['duration_sec'] for t in runs)}
        baseline,optimized = (groups[k] for k in MODES)
        pairs = []
        for repeat in (1,2):
            a = next(t for t in selected if t['mode']=='baseline' and t['repeat']==repeat)
            b = next(t for t in selected if t['mode']=='optimized' and t['repeat']==repeat)
            av,bv = a['metric'],b['metric']
            pairs.append({'repeat':repeat,'requests_match':requests_match(a,b),
                'rms_reduction_percent':percent_reduction(av['spot_m']['rms'],bv['spot_m']['rms']) if av and bv else None,
                'measured_speed_ratio':ratio(bv['linear_speed_mps']['mean'],av['linear_speed_mps']['mean']) if av and bv else None,
                'duration_ratio':ratio(bv['duration_sec'],av['duration_sec']) if av and bv else None})
        reduction = percent_reduction(baseline['mean_run_rms_m'],optimized['mean_run_rms_m'])
        peaks_ok = finite(baseline['worst_peak_m']) and finite(optimized['worst_peak_m']) and optimized['worst_peak_m']<=baseline['worst_peak_m']+1e-9
        comparisons[scenario] = {'baseline':baseline,'optimized':optimized,'pairs':pairs,
            'rms_reduction_percent':reduction,
            'mean_pair_rms_reduction_percent':mean(p['rms_reduction_percent'] for p in pairs),
            'measured_speed_ratio':ratio(optimized['mean_measured_speed_mps'],baseline['mean_measured_speed_mps']),
            'duration_ratio':ratio(optimized['mean_duration_sec'],baseline['mean_duration_sec']),
            'rms_reduction_at_least_50_percent':finite(reduction) and reduction>=50.,
            'worst_peak_not_increased':bool(peaks_ok),
            'requests_match':all(p['requests_match'] for p in pairs)}
    return comparisons


def performance_plot(root,trials):
    fig,axes = plt.subplots(2,3,figsize=(13.,7.),constrained_layout=True)
    for row,scenario in enumerate(SCENARIOS):
        runs = [next(t for t in trials if t['scenario']==scenario and t['mode']==mode and t['repeat']==repeat)
                for repeat in (1,2) for mode in MODES]
        for column,(metric,title) in enumerate((('rms','RMS'),('p95','95th percentile'),('max','Maximum'))):
            ax = axes[row,column]
            for i,run in enumerate(runs):
                value = run['metric']['spot_m'].get(metric) if run['metric'] else None
                if finite(value):
                    ax.bar(i,float(value)*100.,color=COLORS[run['mode']],width=.72)
                    ax.annotate(f'{float(value)*100.:.2f}',(i,float(value)*100.),ha='center',va='bottom',fontsize=8)
                else:
                    ax.text(i,.02,'pending',ha='center',rotation=90,transform=ax.get_xaxis_transform(),fontsize=8)
            ax.set_xticks(range(4),['Base R1','Opt R1','Base R2','Opt R2'])
            ax.set(ylabel='Spot error (cm)',title=('Orbit + lift' if row==0 else 'Stationary lift')+' | '+title)
            ax.grid(axis='y',alpha=.2)
            ax.margins(y=.18)
    fig.suptitle('Same requested motion | Independent target-plane error by repeat',fontsize=16)
    fig.supxlabel('Simulation-time weighting; each repetition is shown separately. Initialization and stationary holds excluded.',fontsize=9,color='#526575')
    fig.savefig(root/'comparison_metrics.png',dpi=155)
    plt.close(fig)


def history_plot(root,trials):
    fig,axes = plt.subplots(3,2,figsize=(13.,10.),constrained_layout=True)
    for column,repeat in enumerate((1,2)):
        for mode in MODES:
            moving = next(t for t in trials if t['scenario']=='orbit_lift' and t['mode']==mode and t['repeat']==repeat)
            rows,_ = selected_with_weights(moving['rows'],PHASES['orbit_lift'])
            if len(rows)>1:
                seconds = np.array([float(r['sim']) for r in rows])
                fraction = 100.*(seconds-seconds[0])/max(seconds[-1]-seconds[0],1e-6)
                errors = [float(r['spot_error_m'])*100. if finite(r.get('spot_error_m')) else np.nan for r in rows]
                axes[0,column].plot(fraction,errors,color=COLORS[mode],label=mode.title(),lw=1.,alpha=.9)
            lifting = next(t for t in trials if t['scenario']=='static_lift' and t['mode']==mode and t['repeat']==repeat)
            for index,phase in enumerate(('lift_up','lift_down')):
                rows,_ = selected_with_weights(lifting['rows'],{phase})
                if len(rows)>1:
                    seconds = np.array([float(r['sim']) for r in rows])
                    fraction = index+(seconds-seconds[0])/max(seconds[-1]-seconds[0],1e-6)
                    for row,(key,scale) in enumerate((('spot_error_m',100.),('beam_deg',1.)),start=1):
                        errors = [float(r[key])*scale if finite(r.get(key)) else np.nan for r in rows]
                        axes[row,column].plot(fraction,errors,color=COLORS[mode],lw=1.,alpha=.9,
                            label=mode.title() if index==0 else None)
        axes[0,column].set(title=f'Orbit + lift | Repeat {repeat}',xlabel='Normalized simulation-time progress (%)',ylabel='Spot error (cm)')
        for row in (1,2):
            axes[row,column].axvline(1.,color='#a0aabb',linestyle='--',lw=.8)
            axes[row,column].set_xticks([0.,.5,1.,1.5,2.],['Up start','Up 50%','Down start','Down 50%','Down end'])
            axes[row,column].set(ylabel='Spot error (cm)' if row==1 else 'Pointing error (deg)',
                title=f'Stationary lift | Repeat {repeat}',xlabel='Each lift leg normalized separately; intervening hold omitted')
        for row in range(3):
            axes[row,column].grid(alpha=.2)
            if axes[row,column].get_legend_handles_labels()[0]: axes[row,column].legend(fontsize=8,loc='upper right')
    fig.suptitle('Independent truth histories | No production error estimate used as ground truth',fontsize=15)
    fig.supxlabel('Raw transient samples retained. Time is normalized for comparison; actual durations and speeds are disclosed in the report.',fontsize=9,color='#526575')
    fig.savefig(root/'tracking_histories.png',dpi=155)
    plt.close(fig)


def trajectory_plot(root,trials):
    fig,axes = plt.subplots(1,2,figsize=(11.,5.5),constrained_layout=True)
    for ax,repeat in zip(axes,(1,2)):
        for mode in MODES:
            trial = next(t for t in trials if t['scenario']=='orbit_lift' and t['mode']==mode and t['repeat']==repeat)
            rows = [r for r in trial['rows'] if r.get('phase') in PHASES['orbit_lift'] and finite(r.get('x')) and finite(r.get('y'))]
            if rows:
                ax.plot([float(r['x']) for r in rows],[float(r['y']) for r in rows],color=COLORS[mode],lw=1.5,label=mode.title())
        ax.add_patch(Rectangle((.85,-1.55),.3,.3,color='#a17a65',label='Configured obstacle'))
        ax.scatter([3.],[-1.4],marker='*',s=100,color='#263444',label='AprilTag center')
        ax.set(title=f'World trajectory | Repeat {repeat}',xlabel='World X (m)',ylabel='World Y (m)',aspect='equal')
        ax.grid(alpha=.2)
        ax.legend(fontsize=8)
    fig.suptitle('Unchanged Nav2 request | Radius 2 m, speed 0.15 m/s, 50-degree front arc',fontsize=14)
    fig.supxlabel('Navigation remains centered on the AprilTag; only lamp tracking is optimized. Paths can vary through closed-loop feedback.',fontsize=9,color='#526575')
    fig.savefig(root/'navigation_comparison.png',dpi=155)
    plt.close(fig)


def report(root):
    root.mkdir(parents=True,exist_ok=True)
    trials = [read_trial(root,f'{mode}_{scenario}_r{repeat}',mode,scenario,repeat)
              for scenario in SCENARIOS for repeat in (1,2) for mode in MODES]
    safety_name = 'optimized_safety' if (root/'optimized_safety').exists() else 'optimized_safety_r1'
    safety = read_trial(root,safety_name,'optimized','safety')
    all_trials = trials+[safety]
    comparisons = compare(trials)
    gates = {
        'all_nine_trials_completed':all(t['complete'] for t in all_trials),
        'all_trial_checks_passed':all(t['success'] for t in all_trials),
        'identities_match_expected_runs':all(t.get('identity_matches',False) for t in all_trials),
        'all_trials_headless':all(t['headless'] and t['viewer_free'] for t in all_trials),
        'all_owned_processes_cleaned':all(t['cleaned'] for t in all_trials),
        'recorded_rms_matches_raw_samples':all(t.get('recorded_rms_matches_raw',False) for t in trials),
    }
    for scenario,comparison in comparisons.items():
        for key in ('requests_match','rms_reduction_at_least_50_percent','worst_peak_not_increased'):
            gates[scenario+'_'+key] = comparison[key]
    complete = gates['all_nine_trials_completed']
    success = all(gates.values())
    summary = {'success':success,'state':'passed' if success else 'failed' if complete else 'incomplete',
        'expected_performance_trials':8,'expected_safety_trials':1,
        'completed_trials':sum(t['complete'] for t in all_trials),
        'passed_trials':sum(t['success'] for t in all_trials),
        'checks_passed':sum(sum(v is True for v in t['result'].get('checks',{}).values()) for t in all_trials),
        'checks_total':sum(len(t['result'].get('checks',{})) for t in all_trials),
        'gates':gates,'comparisons':comparisons,
        'trials':[{k:v for k,v in t.items() if k not in ('rows','result')} for t in all_trials],
        'excluded':'Pilot, exploratory, and unrelated directories are not read.',
        'source_root':str(root)}
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'savefig.facecolor':'white'})
    performance_plot(root,trials)
    history_plot(root,trials)
    trajectory_plot(root,trials)
    comparisons_html = ''
    for scenario,c in comparisons.items():
        b,o = c['baseline'],c['optimized']
        speed_note = ('该场景底盘静止，微小数值速度比不具有实际意义。' if scenario=='static_lift' else
            '实测速度比是优化后 / 基线的平均绝对里程计线速度，包含转向与停车；请求速度保持 0.15 m/s。')
        comparisons_html += f'''<section><h2>{LABELS[scenario]}</h2><table><tr><th>指标 / Metric</th><th>基线 / Baseline</th><th>优化 / Optimized</th></tr>
<tr><td>两次运行 RMS 均值 / Mean run RMS</td><td>{fmt(b['mean_run_rms_m'],' cm',100.)}</td><td>{fmt(o['mean_run_rms_m'],' cm',100.)}</td></tr>
<tr><td>两次运行 P95 均值 / Mean run P95</td><td>{fmt(b['mean_run_p95_m'],' cm',100.)}</td><td>{fmt(o['mean_run_p95_m'],' cm',100.)}</td></tr>
<tr><td>两次运行最差峰值 / Worst peak</td><td>{fmt(b['worst_peak_m'],' cm',100.)}</td><td>{fmt(o['worst_peak_m'],' cm',100.)}</td></tr>
<tr><td>指向角 RMS 均值 / Mean angle RMS</td><td>{fmt(b['mean_run_angle_rms_deg'],'°')}</td><td>{fmt(o['mean_run_angle_rms_deg'],'°')}</td></tr>
<tr><td>底盘里程计平均绝对速度 / Mean measured odometry speed</td><td>{fmt(b['mean_measured_speed_mps'],' m/s')}</td><td>{fmt(o['mean_measured_speed_mps'],' m/s')}</td></tr>
<tr><td>测量区间平均仿真耗时 / Mean measured duration</td><td>{fmt(b['mean_duration_sec'],' s')}</td><td>{fmt(o['mean_duration_sec'],' s')}</td></tr></table>
<p><b>RMS 降低 {fmt(c['rms_reduction_percent'],'%')}</b>；实测速度比 {fmt(c['measured_speed_ratio'])}，耗时比 {fmt(c['duration_ratio'])}。</p>
<p class="muted">{speed_note} 速度和路径的差异会影响误差分布，因此同时给出每次结果、路径和全过程曲线。</p></section>'''
    runs_html = ''.join(f'<tr><td><a href="{escape(t["name"])}/result.json">{escape(t["name"])}</a></td>'
        f'<td class="{"pass" if t["success"] else "fail"}">{"PASS" if t["success"] else "FAILED" if t["complete"] else "PENDING"}</td>'
        f'<td>{sum(v is True for v in t["result"].get("checks",{}).values())}/{len(t["result"].get("checks",{}))}</td>'
        f'<td>{"Yes" if t["headless"] and t["viewer_free"] else "—"}</td><td>{"Yes" if t["cleaned"] else "—"}</td></tr>' for t in all_trials)
    gates_html = ''.join(f'<tr><td>{escape(name)}</td><td class="{"pass" if passed else "fail"}">{"PASS" if passed else "PENDING" if not complete else "FAIL"}</td></tr>' for name,passed in gates.items())
    state_label = {'passed':'全部通过 / PASSED','failed':'未通过全部门槛 / NOT PASSED','incomplete':'运行未完整 / INCOMPLETE'}[summary['state']]
    html = f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Stage 6C tracking comparison</title><style>body{{font:16px/1.6 system-ui,sans-serif;color:#203247;background:#edf2f7;margin:0}}main{{max-width:1200px;margin:auto;padding:28px}}section{{background:white;border-radius:12px;padding:24px;margin:20px 0}}h1,h2{{line-height:1.3}}table{{width:100%;border-collapse:collapse}}th,td{{padding:9px;border-bottom:1px solid #dde5ee;text-align:left}}img{{width:100%;height:auto}}.pass{{color:#177547}}.fail{{color:#b53238}}.muted{{color:#5b6c7e}}code{{overflow-wrap:anywhere}}a{{color:#126c98}}</style>
<main><h1>阶段 6C：移动与升降跟踪精度对照<br><small>Paired headless tracking validation</small></h1>
<p class="{'pass' if success else 'fail'}"><b>{state_label}</b> · {summary['completed_trials']}/9 trials completed · {summary['checks_passed']}/{summary['checks_total']} trial checks passed</p>
<section><h2>对照方法 / Method</h2><p>同一仿真模型、同一照明偏移（右 0.15 m、上 0.10 m）、同一底盘请求和升降请求。基线与优化模式各运行两次：50° 正面绕障并升降，以及底盘静止时上升至 0.30 m 再下降至 0.05 m；另做一次优化模式故障保护检查。</p>
<p>真实灯轴由 Gazebo 底盘真值与同一时刻关节变换计算，再与已知世界平面 x=3 m 求交。控制器发布的误差未作为验收真值。所有指标按仿真时间加权；准备阶段和升降两段之间的静止等待不计入动态误差，移动和升降的瞬态保留。</p>
<p class="muted">Independent ground truth, simulation-time weighting, two paired repeats per performance scenario. P95 is recomputed from phase-weighted raw samples. Earlier pilot runs are excluded.</p></section>
{comparisons_html}<section><h2>每次运行结果 / Per-repeat results</h2><img src="comparison_metrics.png" alt="Independent RMS p95 and peak spot error for every repeat"></section>
<section><h2>完整动态误差 / Dynamic histories</h2><img src="tracking_histories.png" alt="Normalized-time independent tracking error including lift up and down"></section>
<section><h2>路径对照 / Navigation paths</h2><img src="navigation_comparison.png" alt="Measured baseline and optimized paths around the same obstacle"></section>
<section><h2>完成门槛 / Acceptance gates</h2><p>九次试验完成并通过、无查看器进程、全部本次进程清理；两种场景的平均运行 RMS 至少降低 50%，最差峰值不增大，底盘和升降请求相同。未完成的运行不判为成功。</p><table><tr><th>Gate</th><th>Result</th></tr>{gates_html}</table></section>
<section><h2>运行证据 / Trial evidence</h2><table><tr><th>Trial</th><th>Outcome</th><th>Checks</th><th>Headless</th><th>Cleaned</th></tr>{runs_html}</table>
<p><a href="summary.json">summary.json</a> · <code>{escape(str(root))}</code></p></section>
<section><h2>范围与限制 / Scope</h2><p>结果仅代表本机这两组重复仿真，不是统计显著性证明或真实硬件精度保证。照明落点使用标签平面延伸面；没有亮度、照度、材质、阴影或光路遮挡模型。底盘避障不证明光路无遮挡。</p>
<p>路径与执行耗时可能随闭环响应略有变化，因此同时披露实测速度比、耗时比和路径。参数搜索阶段的数据不纳入正式对照。</p></section></main></html>'''
    (root/'index.html').write_text(html,encoding='utf-8')
    (root/'summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',required=True,type=Path,help='Validation root containing the nine fixed trial directories')
    args = parser.parse_args()
    summary = report(args.root.expanduser().resolve())
    print(json.dumps({k:summary[k] for k in ('success','state','completed_trials','passed_trials','checks_passed','checks_total','gates','comparisons')},indent=2,ensure_ascii=False,allow_nan=False))
    raise SystemExit(0 if summary['success'] else 1)


if __name__=='__main__': main()
