"""Read accepted cohorts, recompute 6C metrics, and export traceable report inputs.

No old evidence is modified. New 6D rehearsals are a separate cohort.
"""
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

STAGE = Path(__file__).resolve().parents[1]
PROJECT = STAGE.parent
A = PROJECT/'stage_06_evaluation/artifacts/runs/20261106-114323-075a88'
B = PROJECT/'stage_06b_illumination/artifacts/tests/20261106-6b-final'
C = PROJECT/'stage_06c_tracking_optimization/artifacts/validation'
sys.path.insert(0, str(C.parents[1]))
from lighting_tracking_optimization.report import read_trial, requests_match


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def csv_read(path):
    with path.open(newline='', encoding='utf-8-sig') as stream:
        return list(csv.DictReader(stream))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def tex(value):
    return str(value).replace('_', r'\_').replace('%', r'\%').replace('&', r'\&')


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False)+'\n', encoding='utf-8')


def main():
    out, generated = STAGE/'output', STAGE/'report/generated'
    out.mkdir(exist_ok=True)
    generated.mkdir(parents=True, exist_ok=True)
    checks, evidence = {}, set()

    def check(name, result):
        checks[name] = bool(result)

    a, audit, b, c = read(A/'summary.json'), read(A/'audit.json'), read(B/'result.json'), read(C/'summary.json')
    evidence.update((A/'summary.json', A/'summary.csv', A/'suite.json', A/'audit.json', A/'environment.json',
                     B/'result.json', B/'samples.csv', C/'summary.json', C/'environment.json',
                     C/'velocity_audit.json', C/'execution_notes.json'))
    a_rows = csv_read(A/'summary.csv')
    check('6a_36_accepted_trials', a['passed']==a['finished']==a['planned']==len(a_rows)==36)
    check('6a_previous_186_data_audit', audit['success'] and audit['passed']==186 and audit['failed']==0)
    outcomes = {key:sum(row['outcome']==key for row in a_rows) for key in ('reached_goal','expected_stop')}
    check('6a_21_goal_15_expected_stop', outcomes=={'reached_goal':21, 'expected_stop':15})
    for row in a_rows:
        directory = A/'trials'/row['trial']
        value = read(directory/'result.json')
        check('6a_'+row['trial'], value['success'] and value.get('cleanup_survivors')==[])
        evidence.update((directory/'result.json', directory/'samples.csv'))
    check('6b_96_checks', b['success'] and len(b['checks'])==96 and all(b['checks'].values()))
    check('6b_headless_cleanup', b['headless'] and b['cleanup_survivors']==[] and not b['metrics']['viewer_process_seen'])
    rows, trials = [], {}
    for scenario in ('orbit_lift', 'static_lift'):
        for repeat in (1, 2):
            for mode in ('baseline', 'optimized'):
                name = f'{mode}_{scenario}_r{repeat}'
                item = read_trial(C, name, mode, scenario, repeat)
                trials[name] = item
                check(name, all(item[k] for k in ('success','headless','cleaned','viewer_free','identity_matches','recorded_rms_matches_raw')))
                evidence.update((C/name/'result.json', C/name/'samples.csv', C/name/'events.jsonl'))
                m = item['metric']
                rows.append(dict(trial=name, scenario=scenario, mode=mode, repeat=repeat,
                    rms_cm=100*m['spot_m']['rms'], p95_cm=100*m['spot_m']['p95'],
                    peak_cm=100*m['spot_m']['max'], angle_rms_deg=m['angle_deg']['rms'],
                    mean_actual_speed_mps=m['linear_speed_mps']['mean'], duration_sim_sec=m['duration_sec']))
            check(f'{scenario}_r{repeat}_requests_match', requests_match(
                trials[f'baseline_{scenario}_r{repeat}'], trials[f'optimized_{scenario}_r{repeat}']))
    safety = read(C/'optimized_safety/result.json')
    evidence.update((C/'optimized_safety/result.json', C/'optimized_safety/samples.csv'))
    check('6c_safety', safety['success'] and all(safety['checks'].values()) and safety['cleanup_survivors']==[])
    total = sum(len(t['result']['checks']) for t in trials.values()) + len(safety['checks'])
    check('6c_373_checks', total==c['checks_passed']==c['checks_total']==373)
    check('6c_all_gates', all(c['gates'].values()))
    for scenario in ('orbit_lift', 'static_lift'):
        for mode in ('baseline','optimized'):
            selection = [r for r in rows if r['scenario']==scenario and r['mode']==mode]
            expected = c['comparisons'][scenario][mode]
            check(f'{scenario}_{mode}_aggregate', math.isclose(
                sum(r['rms_cm'] for r in selection)/200., expected['mean_run_rms_m'], abs_tol=1e-12)
                and math.isclose(max(r['peak_cm'] for r in selection)/100., expected['worst_peak_m'], abs_tol=1e-12))

    numeric = lambda key: [float(row[key]) for row in a_rows if row[key]]
    result = dict(
        date='2026-11-06', units='SI unless explicitly suffixed cm, deg, percent or MiB',
        stage6a=dict(source=str(A.relative_to(PROJECT)), trials=36, scenarios=12, repeats=3,
            outcomes=outcomes, groups=a['groups'], min_clearance_m=min(numeric('min_clearance_m')),
            max_beam_deg=max(numeric('beam_max_deg')), min_coverage=min(numeric('beam_coverage')),
            max_stop_wall_sec=max(numeric('stop_response_wall_sec')),
            cpu_mean_core_range=[min(numeric('cpu_core_percent_mean'))/100, max(numeric('cpu_core_percent_mean'))/100],
            peak_sum_process_rss_mib=max(numeric('rss_peak_mib'))),
        stage6b=dict(source=str(B.relative_to(PROJECT)), checks=96,
            static_peak_m=max(x['spot_error_m']['max'] for x in b['static'].values()),
            moving=b['metrics'], stop_wall_sec=b['source_loss_stop_wall_sec']),
        stage6c=dict(source=str(C.relative_to(PROJECT)), trials=9, checks=373,
            comparisons=c['comparisons'], per_run=rows, stop_wall_sec=safety['stop_response_wall_sec'],
            execution_notes=read(C/'execution_notes.json')),
        audit=dict(success=all(checks.values()), checks=checks))
    rehearsal = STAGE/'artifacts/rehearsal-final/summary.json'
    if rehearsal.exists():
        result['stage6d_rehearsal'] = read(rehearsal)
        check('6d_three_chapters_123_checks', result['stage6d_rehearsal']['success']
              and result['stage6d_rehearsal']['completed']==3
              and result['stage6d_rehearsal']['checks_passed']==result['stage6d_rehearsal']['checks_total']==123)
        evidence.add(rehearsal)
        evidence.update(rehearsal.parent.glob('*/result.json'))
    result['audit']['success'] = all(checks.values())
    write_json(out/'results.json', result)
    with (out/'tracking_comparison.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)
    with (out/'scenario_results.csv').open('w', newline='', encoding='utf-8') as stream:
        fields = ['scenario','trials','passed','reached_goal','expected_stop','min_clearance_m','max_stop_wall_sec']
        writer = csv.DictWriter(stream, fieldnames=fields); writer.writeheader()
        for name,g in a['groups'].items():
            writer.writerow(dict(scenario=name, **{k:g[k] for k in fields[1:5]},
                min_clearance_m=g['metrics']['min_clearance_m']['min'],
                max_stop_wall_sec=g['metrics']['stop_response_wall_sec']['max']))
    write_json(out/'evidence_manifest.json', dict(project_relative_paths=True,
        files=[dict(path=str(p.relative_to(PROJECT)), bytes=p.stat().st_size, sha256=sha(p))
               for p in sorted(evidence) if p.is_file()]))

    macros = {'OrbitBase':(c['comparisons']['orbit_lift']['baseline']['mean_run_rms_m']*100,'.2f'),
        'OrbitOpt':(c['comparisons']['orbit_lift']['optimized']['mean_run_rms_m']*100,'.2f'),
        'OrbitGain':(c['comparisons']['orbit_lift']['rms_reduction_percent'],'.2f'),
        'LiftBase':(c['comparisons']['static_lift']['baseline']['mean_run_rms_m']*100,'.2f'),
        'LiftOpt':(c['comparisons']['static_lift']['optimized']['mean_run_rms_m']*100,'.2f'),
        'LiftGain':(c['comparisons']['static_lift']['rms_reduction_percent'],'.2f'),
        'OrbitPeakBase':(c['comparisons']['orbit_lift']['baseline']['worst_peak_m']*100,'.2f'),
        'OrbitPeakOpt':(c['comparisons']['orbit_lift']['optimized']['worst_peak_m']*100,'.2f'),
        'LiftPeakBase':(c['comparisons']['static_lift']['baseline']['worst_peak_m']*100,'.2f'),
        'LiftPeakOpt':(c['comparisons']['static_lift']['optimized']['worst_peak_m']*100,'.2f'),
        'SixAStop':(result['stage6a']['max_stop_wall_sec'],'.3f'),
        'SixAClearance':(result['stage6a']['min_clearance_m'],'.3f'),
        'SixAAngle':(result['stage6a']['max_beam_deg'],'.2f'),
        'SixACoverage':(100*result['stage6a']['min_coverage'],'.2f'),
        'SixBStatic':(1000*result['stage6b']['static_peak_m'],'.2f'),
        'SixCStop':(result['stage6c']['stop_wall_sec'],'.3f')}
    (generated/'numbers.tex').write_text('% Generated from accepted evidence; do not hand-edit.\n'+
        '\n'.join('\\newcommand{\\'+key+'}{'+format(value,fmt)+'}' for key,(value,fmt) in macros.items())+'\n')
    lines = []
    for r in rows:
        lines.append(f"{'Orbit + lift' if r['scenario']=='orbit_lift' else 'Stationary lift'} & {r['repeat']} & "
                     f"{r['mode'].title()} & {r['rms_cm']:.2f} & {r['p95_cm']:.2f} & {r['peak_cm']:.2f} "+r'\\')
    (generated/'repeat_rows.tex').write_text(
        r'\begin{tabular}{@{}lclrrr@{}}\toprule'+'\n'+
        r'Scenario & Repeat & Controller & RMS & P95 & Peak\\\midrule'+'\n'+
        '\n'.join(lines)+'\n'+r'\bottomrule\end{tabular}'+'\n')
    lines = []
    labels = {'clear_default':'Clear, default','clear_slow':'Clear, slower','clear_radius':'Clear, larger radius',
        'static_obstacle':'Fixed obstacle','shifted_obstacle':'Shifted obstacle','dynamic_obstacle':'Obstacle inserted in motion',
        'lift_detour':'Lift during detour','blocked_sector':'Fully blocked front region','tag_loss':'Tag hidden',
        'scan_loss':'Scan source paused','manual_takeover':'Manual takeover event','emergency_stop':'Software emergency stop'}
    for name,g in a['groups'].items():
        stop = g['metrics']['stop_response_wall_sec']['max']
        lines.append(f"{labels[name]} & {g['passed']}/3 & {'Goal' if g['reached_goal'] else 'Expected stop'} & "
                     + (f'{stop:.3f}' if stop is not None else '--')+r' \\')
    (generated/'scenario_rows.tex').write_text(
        r'\begin{tabular}{@{}lclr@{}}\toprule'+'\n'+
        r'Scenario & Pass & Expected outcome & Stop (s)\\\midrule'+'\n'+
        '\n'.join(lines)+'\n'+r'\bottomrule\end{tabular}'+'\n')
    print(json.dumps(dict(success=all(checks.values()), checks=len(checks), evidence_files=len(evidence),
        failed=[k for k,v in checks.items() if not v]),indent=2))
    if not all(checks.values()): raise SystemExit(1)


if __name__=='__main__': main()
