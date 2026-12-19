"""Offline Stage 6B report; reads recorded evidence and never starts ROS or a GUI."""
import argparse
import csv
from html import escape
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Patch, Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np


PROJECT = Path(__file__).resolve().parents[2]
STATIC_PHASES = ('positive_offset', 'negative_offset', 'center_reset', 'orbit_offset')
LABELS = {'positive_offset': 'Right +0.15 / up +0.10 m',
          'negative_offset': 'Right -0.12 / up -0.08 m',
          'center_reset': 'Tag center (0, 0)',
          'orbit_offset': 'Orbit offset (+0.15, +0.10 m)'}
PHASE_COLORS = {'Static': '#e0f1e7', 'Navigation': '#d9eafb',
                'Navigation + lift': '#e9dff6', 'Source loss': '#f9d8d8',
                'Recovery': '#d5eeee', 'Setup / hold': '#eeeeee'}


def read_json(path, default=None):
    return json.loads(path.read_text(encoding='utf-8')) if path.exists() else default


def number(value):
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return math.nan
    return parsed if math.isfinite(parsed) else math.nan


def array(rows, key):
    return np.asarray([number(row.get(key)) for row in rows], dtype=float)


def maximum(values):
    finite = np.asarray([number(v) for v in values], dtype=float)
    finite = finite[np.isfinite(finite)]
    return float(finite.max()) if finite.size else None


def fmt(value, unit='', scale=1., digits=2):
    return 'N/A' if not math.isfinite(number(value)) else f'{float(value)*scale:.{digits}f}{unit}'


def axes_from_normal(value):
    normal = np.asarray(value, dtype=float)
    normal /= np.linalg.norm(normal)
    up = np.array([0., 0., 1.]) - normal[2] * normal
    up /= np.linalg.norm(up)
    return np.cross(up, normal), up


def valid_beam(beam):
    if not beam or not beam.get('valid'):
        return False
    for key in ('origin', 'axis', 'hit', 'desired_point', 'plane_center', 'plane_normal'):
        values = np.asarray(beam.get(key), dtype=float)
        if values.shape != (3,) or not np.all(np.isfinite(values)):
            return False
    return np.linalg.norm(beam['plane_normal']) > 1e-8


def phase_group(phase):
    if any(phase.startswith(name) for name in STATIC_PHASES):
        return 'Static'
    return {'navigation': 'Navigation', 'injected': 'Navigation + lift',
            'source_loss': 'Source loss', 'recovered': 'Recovery'}.get(phase, 'Setup / hold')


def shade_phases(ax, rows, times):
    start, previous = 0, None
    groups = [phase_group(row.get('phase', '')) for row in rows]
    for i in range(len(rows) + 1):
        group = groups[i] if i < len(rows) else None
        if group != previous:
            if previous is not None and np.isfinite(times[start]) and np.isfinite(times[i - 1]):
                ax.axvspan(times[start], times[i - 1], color=PHASE_COLORS[previous],
                           alpha=.7, linewidth=0, zorder=-10)
            start, previous = i, group


def draw_beam(ax, beam):
    origin, hit, desired, center = (np.asarray(beam[key], dtype=float) for key in
                                     ('origin', 'hit', 'desired_point', 'plane_center'))
    right, up = axes_from_normal(beam['plane_normal'])
    ring = beam.get('footprint_ring') or []
    points = [np.asarray(p, dtype=float) for p in ring if p is not None]
    extent = max(.40, max((np.linalg.norm(p-center) for p in points), default=.3) + .08)
    corners = [center + a*right + b*up for a, b in
               ((-extent, -extent), (extent, -extent), (extent, extent), (-extent, extent))]
    ax.add_collection3d(Poly3DCollection([corners], facecolors='#c5d0db', alpha=.22,
                                       edgecolors='#8292a3', linewidths=.8))
    faces = []
    footprint = []
    for i, a in enumerate(ring):
        b = ring[(i+1) % len(ring)]
        if a is not None and b is not None:
            faces.append([origin, a, b])
            footprint.append([hit, a, b])
    if faces:
        ax.add_collection3d(Poly3DCollection(faces, facecolors='#27a9df', alpha=.07,
                                           edgecolors='none'))
        ax.add_collection3d(Poly3DCollection(footprint, facecolors='#f0bf42', alpha=.40,
                                           edgecolors='none'))
        # Preserve gaps in clipped footprints rather than joining missing edges.
        for i, a in enumerate(ring):
            b = ring[(i+1) % len(ring)]
            if a is not None and b is not None:
                ax.plot(*np.asarray([a, b]).T, color='#c39413', linewidth=1.)
    ax.plot(*np.asarray([origin, hit]).T, color='#168ac1', linewidth=2., label='Actual lamp axis')
    for p, marker, color, label in ((origin, 'o', '#334155', 'Lamp origin'),
                                  (center, 's', '#58667e', 'AprilTag center'),
                                  (desired, 'x', '#15803d', 'Desired point'),
                                  (hit, 'o', '#dc9b16', 'Actual plane hit')):
        ax.scatter(*p, marker=marker, color=color, s=40, label=label, depthshade=False)
    ax.plot(*np.asarray([hit, desired]).T, color='#d64a4a', linewidth=2.)
    bounds = np.asarray([origin, *corners, hit, desired])
    lo, hi = bounds.min(axis=0), bounds.max(axis=0)
    spans = np.maximum(hi-lo, .5)
    mid = (lo+hi)/2
    for setter, c, width in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), mid, spans):
        setter(c-width*.60, c+width*.60)
    ax.set_box_aspect(spans)
    ax.view_init(elev=23., azim=-66.)
    ax.set(xlabel='odom X (m)', ylabel='odom Y (m)', zlabel='odom Z (m)',
           title=f'Measured static beam — {beam.get("half_angle_deg", 5.):g} deg half-angle')
    ax.legend(loc='upper left', fontsize=8, framealpha=.9)


def draw_target_plane(ax, snapshots):
    colors = ['#147f47', '#7040aa', '#52667f', '#0c8bc5']
    for index, (phase, beam) in enumerate(snapshots.items()):
        center = np.asarray(beam['plane_center'])
        right, up = axes_from_normal(beam['plane_normal'])
        def project(point):
            delta = np.asarray(point)-center
            return np.array([delta@right, delta@up])
        desired, hit = project(beam['desired_point']), project(beam['hit'])
        color = colors[index % len(colors)]
        ax.scatter(*desired, marker='x', s=75, color=color, label=LABELS.get(phase, phase), zorder=5)
        ax.scatter(*hit, marker='o', s=25, color=color, zorder=4)
        ax.plot(*np.asarray([hit, desired]).T, color=color, linewidth=1.)
        ring = beam.get('footprint_ring') or []
        for i, a in enumerate(ring):
            b = ring[(i+1) % len(ring)]
            if a is not None and b is not None:
                ax.plot(*np.asarray([project(a), project(b)]).T, color=color, alpha=.45, linewidth=.8)
    ax.scatter(0., 0., marker='s', color='#182b40', s=45, label='AprilTag center', zorder=6)
    ax.axhline(0., color='#b4bfca', linewidth=.7)
    ax.axvline(0., color='#b4bfca', linewidth=.7)
    ax.set(xlabel='Semantic right from AprilTag center (m)', ylabel='Semantic up (m)',
           title='Target-plane view: x = requested, dot = measured hit')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(alpha=.2)
    ax.legend(fontsize=8, loc='best')


def overview(out, rows, snapshots, fallback):
    fig = plt.figure(figsize=(15., 10.8), constrained_layout=True)
    grid = fig.add_gridspec(2, 2, height_ratios=[1.25, 1.])
    beam = next(iter(snapshots.values()), fallback)
    space = fig.add_subplot(grid[0, 0], projection='3d')
    if valid_beam(beam):
        draw_beam(space, beam)
    else:
        space.text2D(.2, .5, 'No valid measured beam snapshot', transform=space.transAxes)
    plane = fig.add_subplot(grid[0, 1])
    draw_target_plane(plane, snapshots or ({'recorded_sample': beam} if valid_beam(beam) else {}))
    times = array(rows, 'sim')
    finite_time = times[np.isfinite(times)]
    times = times - (finite_time[0] if finite_time.size else 0.)
    # Before the first accepted static measurement the lamp is still being
    # initialized; its unaligned ray can dwarf the useful tracking history.
    # Keep the original time axis and retain every subsequent offset-change,
    # navigation, lift, target-loss and recovery transient without filtering.
    first_static = next((i for i, row in enumerate(rows)
                         if row.get('phase') in STATIC_PHASES), 0)
    history_rows, history_times = rows[first_static:], times[first_static:]
    if first_static and np.isfinite(times[first_static]):
        history_note = (f'History starts at first accepted static sample (t = {times[first_static]:.1f} s). '
                        'Earlier initialization is retained in CSV; all later transitions are shown.')
    else:
        history_note = 'Full recorded history; missing measurements remain gaps.'
    for column, key, scale, ylabel, title in (
            (0, 'beam_deg', 1., 'Pointing error (deg)', 'Independent lamp-axis measurement'),
            (1, 'spot_error_m', 100., 'Spot position error (cm)', 'Independent hit on the known target plane')):
        ax = fig.add_subplot(grid[1, column])
        shade_phases(ax, history_rows, history_times)
        ax.plot(history_times, array(history_rows, key)*scale, color='#234d73', linewidth=1.)
        ax.set(xlabel='Simulation time since first sample (s)', ylabel=ylabel, title=title)
        ax.set_ylim(bottom=0.)
        ax.grid(alpha=.25)
        ax.legend(handles=[Patch(facecolor=color, label=phase) for phase, color in PHASE_COLORS.items()],
                  loc='upper right', fontsize=8, ncol=2)
    fig.suptitle('Stage 6B | Geometric illumination and continuous target tracking', fontsize=17)
    fig.supxlabel(history_note, fontsize=9, color='#556270')
    fig.savefig(out/'illumination_overview.png', dpi=155)
    plt.close(fig)


def navigation(out, rows, result):
    moving = [row for row in rows if row.get('phase') in ('navigation', 'injected')
              and math.isfinite(number(row.get('x'))) and math.isfinite(number(row.get('y')))]
    if not moving:
        return False
    # This file's producer uses world [3, -1.4, 1.25] for the test target.
    # Recover its XY center from the recorded desired point and semantic offset.
    center = np.array([number(moving[0].get('desired_x')),
                       number(moving[0].get('desired_y')) + number(moving[0].get('offset_right_m'))])
    if not np.all(np.isfinite(center)):
        return False
    xy = np.column_stack([array(moving, 'x'), array(moving, 'y')])
    case = result.get('case', {})
    angle = math.radians(number(case.get('obstacle_angle', 0.)))
    obstacle = center - 2.*np.array([math.cos(angle), math.sin(angle)])
    fig, ax = plt.subplots(figsize=(9., 7.), constrained_layout=True)
    ax.add_patch(Circle(center, float(case.get('radius', 2.)), fill=False, linestyle='--',
                        color='#94a3b8', label='Requested tag-centered radius'))
    ax.add_patch(Rectangle(obstacle-.15, .3, .3, color='#ad6e58', alpha=.8,
                           label='Configured test obstacle (0.30 m square)'))
    ax.plot(*xy.T, color='#1e73a6', linewidth=2., label='Measured base path')
    ax.scatter(*xy[0], color='#1d9157', marker='o', s=60, label='Start', zorder=4)
    ax.scatter(*xy[-1], color='#b33c58', marker='s', s=60, label='Finish', zorder=4)
    ax.scatter(*center, color='#222b3c', marker='*', s=150, label='Original AprilTag center', zorder=4)
    for row in moving[::max(1, len(moving)//12)]:
        origin = np.array([number(row.get('origin_x')), number(row.get('origin_y'))])
        desired = np.array([number(row.get('desired_x')), number(row.get('desired_y'))])
        if np.all(np.isfinite(origin)) and np.all(np.isfinite(desired)):
            ax.plot(*np.asarray([origin, desired]).T, color='#e2ad2c', alpha=.35, linewidth=.8)
    ax.set(xlabel='World X (m)', ylabel='World Y (m)',
           title='Finite front-side orbit with an offset illumination point')
    ax.set_aspect('equal')
    ax.grid(alpha=.2)
    ax.legend(fontsize=9, loc='best')
    fig.supxlabel('Yellow segments show requested directions; they do not test beam occlusion.',
                  fontsize=9, color='#556270')
    fig.savefig(out/'navigation.png', dpi=155, bbox_inches='tight')
    plt.close(fig)
    return True


def report(out):
    result = read_json(out/'result.json')
    if not isinstance(result, dict):
        raise ValueError('result.json is required; wait for the headless test to finish')
    with (out/'samples.csv').open(newline='', encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    snapshots = {}
    for phase in STATIC_PHASES:
        snapshot = read_json(out/(phase+'_beam.json'))
        if valid_beam(snapshot):
            snapshots[phase] = snapshot
    fallback = None
    if not snapshots and (out/'beam_status.jsonl').exists():
        with (out/'beam_status.jsonl').open(encoding='utf-8') as stream:
            for line in stream:
                candidate = json.loads(line)
                if valid_beam(candidate):
                    fallback = candidate
                    break
    static = [row for row in rows if row.get('phase') in STATIC_PHASES]
    moving = [row for row in rows if row.get('phase') in ('navigation', 'injected')]
    checks = result.get('checks', {})
    summary = {
        'success': bool(result.get('success')), 'outcome': result.get('outcome', 'unknown'),
        'checks_passed': sum(value is True for value in checks.values()), 'checks_total': len(checks),
        'sample_count': len(rows), 'static_sample_count': len(static), 'moving_sample_count': len(moving),
        'static_max_pointing_deg': maximum(row.get('beam_deg') for row in static),
        'static_max_spot_error_m': maximum(row.get('spot_error_m') for row in static),
        'moving_max_pointing_deg': maximum(row.get('beam_deg') for row in moving),
        'moving_max_spot_error_m': maximum(row.get('spot_error_m') for row in moving),
        'headless': bool(result.get('headless')), 'source_artifacts': str(out),
        'failed_checks': [key for key, value in checks.items() if value is not True],
    }
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10,
                         'axes.titleweight': 'semibold', 'savefig.facecolor': 'white'})
    overview(out, rows, snapshots, fallback)
    has_navigation = navigation(out, rows, result)
    metrics = result.get('metrics', {})
    static_table = ''.join(
        f'<tr><td>{escape(LABELS[phase])}</td><td>{fmt(data.get("beam_deg", {}).get("max"), "°")}</td>'
        f'<td>{fmt(data.get("spot_error_m", {}).get("max"), " cm", 100.)}</td></tr>'
        for phase, data in result.get('static', {}).items() if phase in LABELS)
    check_table = ''.join(f'<tr><td>{escape(key)}</td><td class="{"pass" if value is True else "fail"}">'
                          f'{"PASS" if value is True else "FAIL"}</td></tr>' for key, value in checks.items())
    state = '通过 / PASSED' if summary['success'] else '未通过 / NOT PASSED'
    source = escape(str(out))
    html = f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Stage 6B illumination report</title>
<style>body{{font:16px/1.6 system-ui,sans-serif;color:#203247;background:#eef3f8;margin:0}}
main{{max-width:1150px;margin:auto;padding:30px}}section,.card{{background:white;border-radius:12px;padding:22px;margin:18px 0}}
h1,h2{{line-height:1.25}}.cards{{display:grid;grid-template-columns:repeat(auto-fit,minmax(210px,1fr));gap:14px}}
.card{{margin:0}}.card strong{{display:block;font-size:26px;color:#145e88}}img{{width:100%;height:auto}}
table{{width:100%;border-collapse:collapse}}th,td{{padding:8px 12px;border-bottom:1px solid #dce4ed;text-align:left}}
.pass{{color:#16723e}}.fail{{color:#b52e37}}.muted{{color:#586b7b}}code{{overflow-wrap:anywhere}}a{{color:#116997}}
</style><main><h1>阶段 6B：照明落点与持续跟踪<br><small>Geometric illumination report</small></h1>
<p class="{'pass' if summary['success'] else 'fail'}"><b>{state}</b> · {summary['checks_passed']} / {summary['checks_total']} checks ·
{summary['sample_count']} recorded samples · 后台运行 / headless: {summary['headless']}</p>
<div class="cards"><div class="card">静止最大落点误差 / Static max<strong>{fmt(summary['static_max_spot_error_m'], ' cm', 100.)}</strong></div>
<div class="card">移动峰值指向误差 / Moving peak<strong>{fmt(summary['moving_max_pointing_deg'], '°')}</strong></div>
<div class="card">移动最大落点误差 / Moving spot peak<strong>{fmt(summary['moving_max_spot_error_m'], ' cm', 100.)}</strong></div></div>
<section><h2>光束、目标平面与误差记录</h2><img src="illumination_overview.png" alt="Measured beam geometry, target-plane offset points and independent error histories">
<p>三维图使用实际记录的 odom 坐标。平面视图以 AprilTag 中心为原点，向右、向上定义偏移。叉号表示期望照明点，圆点表示灯轴与目标平面的实际交点。不同静止配置叠加展示，未同时运行。</p>
<p class="muted">The error histories use independent simulator ground truth and time-aligned joint transforms. Missing measurements remain gaps.
The plots begin with the first accepted static sample; earlier initialization remains in samples.csv. Every later offset-change, navigation, lift, source-loss and recovery transient is retained.
Static metrics exclude settling; moving metrics include navigation and lift transitions. Source-loss and recovery phases are displayed separately.</p>
<table><thead><tr><th>静止配置 / Static configuration</th><th>最大角误差 / Max angle</th><th>最大落点误差 / Max spot</th></tr></thead><tbody>{static_table}</tbody></table></section>
{('<section><h2>绕行与照明方向 / Navigation</h2><img src="navigation.png" alt="Measured base trajectory around original AprilTag center and configured obstacle">' +
  '<p>绕行圆心仍为原始 AprilTag 中心；照明点的偏移只改变灯头目标。黄色线段仅显示照明方向，不代表光路无遮挡。</p>' +
  f'<p>独立底盘几何间隙 / measured base clearance: {fmt(metrics.get("min_clearance_m"), " m")}; ' +
  f'完成角度 / swept angle: {fmt(metrics.get("swept_angle_deg"), "°")}; ' +
  f'原始目标可见率 / target visible: {fmt(metrics.get("target_visible_ratio"), "%", 100.)}.</p></section>') if has_navigation else ''}
<section><h2>模型范围 / Limitations</h2><p>当前显示的是光线和圆锥与 AprilTag 所在无限平面的几何相交结果，不是物理照明渲染。未模拟亮度、照度、材质、阴影或障碍物对光束的遮挡。
底盘避障和光束遮挡是不同的问题；报告中的底盘间隙不能证明光路无遮挡。</p>
<p class="muted">Geometric ray/cone projection only: no photometric intensity, material response, shadows, or obstacle-occlusion model. Base obstacle clearance does not imply a clear light path.</p>
<p>动态最大误差包含移动与升降过程中的瞬态。该次试验结果不替代真实硬件标定，也不代表统计重复试验。</p></section>
<section><h2>检查明细 / Checks</h2><table><thead><tr><th>Check</th><th>Result</th></tr></thead><tbody>{check_table}</tbody></table>
{('<p class="fail">'+escape(str(result.get('error')))+' </p>') if result.get('error') else ''}</section>
<section><h2>数据来源 / Evidence</h2><p><code>{source}</code></p>
<p><a href="result.json">result.json</a> · <a href="samples.csv">samples.csv</a> · <a href="beam_status.jsonl">beam_status.jsonl</a> ·
<a href="report_summary.json">report_summary.json</a></p><p class="muted">Generated offline by {escape(str(PROJECT/'stage_06b_illumination/lighting_illumination/report.py'))}.</p></section></main></html>'''
    (out/'index.html').write_text(html, encoding='utf-8')
    (out/'report_summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False), encoding='utf-8')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True,
                        help='Completed headless_test artifact directory; report is written here')
    args = parser.parse_args()
    out = args.out.expanduser().resolve()
    if not out.is_dir():
        parser.error('The completed artifact directory does not exist')
    print(json.dumps(report(out), indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == '__main__':
    main()
