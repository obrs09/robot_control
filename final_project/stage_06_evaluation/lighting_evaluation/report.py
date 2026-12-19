"""Offline CSV/HTML/PNG outputs. Never opens a browser or plotting window."""
import csv
import html
import json
from pathlib import Path
import math
from .processes import atomic_json
from .metrics import stats


def flatten(folder, result):
    m=result.get('metrics',{}); c=result['case']
    return {'trial':folder.name,'case':c['name'],'repeat':c.get('repeat'), 'passed':result['success'],
        'outcome':result['outcome'],'reason':result.get('error',result.get('stop_reason','')),
        'radius_m':c['radius'],'speed_mps':c['speed'],'angle_deg':c['angle'],
        'beam_mean_deg':m.get('beam',{}).get('mean'),'beam_p95_deg':m.get('beam',{}).get('p95'),
        'beam_max_deg':m.get('beam',{}).get('max'),'beam_coverage':m.get('beam_coverage'),
        'visible_ratio':m.get('target_visible_ratio'),'arc_radius_mean_deviation_m':m.get('arc_radius_deviation_m',{}).get('mean'),
        'endpoint_radius_error_m':m.get('endpoint_radius_error_m'),'min_clearance_m':m.get('min_clearance_m'),
        'path_length_m':m.get('path_length_m'),'sim_sec':m.get('sim_sec'),'wall_sec':m.get('wall_sec'),
        'real_time_factor':m.get('real_time_factor'),'plans':m.get('plans'),
        'stop_response_wall_sec':result.get('stop_response_wall_sec'),
        'cpu_core_percent_mean':m.get('cpu_core_percent',{}).get('mean'),'rss_peak_mib':m.get('rss_mib',{}).get('max')}


def generate(run, plots=True):
    results=[(p.parent,json.loads(p.read_text())) for p in sorted((run/'trials').glob('*/result.json'))]
    rows=[flatten(p,r) for p,r in results]
    state=json.loads((run/'run.json').read_text())
    summary={'run_id':run.name,'state':state['state'],'planned':state['total'],'finished':len(rows),
        'passed':sum(r['passed'] for r in rows),'failed':sum(not r['passed'] and r['outcome']!='cancelled' for r in rows),
        'cancelled':sum(r['outcome']=='cancelled' for r in rows),'groups':{}}
    for name in dict.fromkeys(r['case'] for r in rows):
        group=[r for r in rows if r['case']==name]
        summary['groups'][name]={'trials':len(group),'passed':sum(r['passed'] for r in group),
            'reached_goal':sum(r['outcome']=='reached_goal' for r in group),
            'expected_stop':sum(r['outcome']=='expected_stop' for r in group),
            'metrics':{k:stats(r[k] for r in group) for k in ('beam_mean_deg','beam_p95_deg','beam_max_deg',
                'min_clearance_m','wall_sec','path_length_m','cpu_core_percent_mean','rss_peak_mib','stop_response_wall_sec')}}
    atomic_json(run/'summary.json',summary)
    if rows:
        with (run/'summary.csv').open('w',newline='',encoding='utf-8-sig') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    if plots and rows: draw(run,rows,results)
    columns=['trial','passed','outcome','beam_p95_deg','beam_max_deg','min_clearance_m','wall_sec','cpu_core_percent_mean','rss_peak_mib','reason']
    def value(v): return f'{v:.3f}' if isinstance(v,float) else str(v) if v is not None else '—'
    labels=['实验','通过','结果分类','指向误差 P95 (°)','最大指向误差 (°)','最小间距 (m)','用时 (s)','平均 CPU (%)','峰值 RSS (MiB)','结束原因']
    table='<tr>'+''.join('<th>'+html.escape(label)+'</th>' for label in labels)+'</tr>'
    for row in rows:
        table+='<tr class="'+('pass' if row['passed'] else 'fail')+'">'+''.join('<td>'+html.escape(value(row[k]))+'</td>' for k in columns)+'</tr>'
    images=''.join(f'<img src="{name}" alt="{name}">' for name in ('overview.png','trajectories.png') if (run/name).exists())
    page=f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>阶段 6A 实验报告</title>
<style>body{{font:15px system-ui,sans-serif;background:#f1f5f9;color:#172033;margin:30px}}main{{max-width:1400px;margin:auto;background:white;padding:28px;border-radius:12px}}h1{{font-size:26px}}table{{border-collapse:collapse;font-size:12px}}th,td{{padding:8px;border:1px solid #ddd;text-align:left}}th{{background:#e2e8f0}}.fail{{background:#fee2e2}}img{{width:100%;height:auto}}.scroll{{overflow:auto}}p{{line-height:1.7}}</style><main>
<h1>阶段 6A · 后台仿真实验</h1><p>批次：{html.escape(run.name)} · 状态：{html.escape(state['state'])}<br>
已结束 {len(rows)} / {state['total']} 次；通过 {summary['passed']}；失败 {summary['failed']}；取消 {summary['cancelled']}。</p>
<p>每次实验新建场景。正面有限圆弧、静止单面标签；完全封路及故障后的正确停车属于 expected_stop，不计为到达终点。
灯头误差由同一仿真时刻的底盘真值和灯头 TF 计算。采样约 20 Hz（墙钟）；表内分位数是采样分位数。绕障距离偏离单列记录，不把必要绕行当成圆弧跟踪失败。
CPU 100% 表示占用一个逻辑核；RSS 是实验进程树内存之和，共享页可能重复计算。资源统计包含启动，运动指标排除启动和结束后的保持段。单个批次不代表所有场景的成功概率。</p>
<p><a href="summary.csv">逐次 CSV</a> · <a href="summary.json">按场景统计 JSON</a> · <a href="suite.json">冻结的实验配置</a> · <a href="environment.json">环境与源码指纹</a> · <a href="batch.log">批次日志</a></p>
{images}<div class="scroll"><table>{table}</table></div></main></html>'''
    (run/'summary.html').write_text(page,encoding='utf-8')


def draw(run,rows,results):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    from matplotlib.patches import Rectangle
    names=list(dict.fromkeys(r['case'] for r in rows))
    fig,axes=plt.subplots(2,2,figsize=(15,9),constrained_layout=True)
    for ax,key,title in zip(axes.flat,['beam_p95_deg','min_clearance_m','cpu_core_percent_mean','rss_peak_mib'],
            ['Lamp error: trial 95th percentile (deg)','Minimum obstacle clearance (m)',
             'Mean process-tree CPU (100% = one core)','Peak summed process-tree RSS (MiB)']):
        seen=set()
        styles={'reached_goal':('#0284c7','o'),'expected_stop':('#059669','^'),'failed':('#dc2626','x'),'cancelled':('#64748b','x')}
        for i,name in enumerate(names):
            for r in rows:
                if r['case']!=name or r[key] is None: continue
                outcome=r['outcome']; color,marker=styles[outcome]
                ax.scatter(i,r[key],color=color,marker=marker,s=26,label=outcome if outcome not in seen else None)
                seen.add(outcome)
        ax.set_xticks(range(len(names)),names,rotation=45,ha='right',fontsize=8)
        ax.set_title(title); ax.grid(axis='y',alpha=.25); ax.legend(fontsize=8)
    fig.savefig(run/'overview.png',dpi=150); plt.close(fig)
    chosen=[]
    for name in ('clear_default','static_obstacle','dynamic_obstacle','lift_detour'):
        match=next(((p,r) for p,r in results if r['case']['name']==name and r['success']),None)
        if match: chosen.append(match)
    if not chosen: return
    fig,axes=plt.subplots(1,len(chosen),figsize=(5*len(chosen),5),constrained_layout=True,squeeze=False)
    for ax,(p,result) in zip(axes.flat,chosen):
        with (p/'samples.csv').open() as f: samples=[s for s in csv.DictReader(f) if s['phase'] in ('navigation','injected') and s['x']]
        if not samples: continue
        x,y=[float(s['x']) for s in samples],[float(s['y']) for s in samples]
        t=np.linspace(-math.radians(42),math.radians(42),200); radius=result['case']['radius']
        ax.plot(3.-radius*np.cos(t),-1.4-radius*np.sin(t),'--',color='#94a3b8',label='Nominal radius')
        ax.plot(x,y,color='#0284c7',label='Actual trajectory'); ax.scatter(x[0],y[0],c='green'); ax.scatter(x[-1],y[-1],c='red',marker='x')
        ax.scatter(3.,-1.4,c='black',marker='*',s=80,label='AprilTag')
        if result['case']['kind'] in ('static','dynamic','lift'):
            a=math.radians(result['case'].get('obstacle_angle',0.))
            ax.add_patch(Rectangle((3.-2*math.cos(a)-.15,-1.4-2*math.sin(a)-.15),.3,.3,color='#f97316'))
        ax.set(title=result['case']['name'],xlabel='World x (m)',ylabel='World y (m)',aspect='equal'); ax.grid(alpha=.2); ax.legend(fontsize=8)
    fig.savefig(run/'trajectories.png',dpi=150); plt.close(fig)
