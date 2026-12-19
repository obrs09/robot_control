"""Export independent Gazebo ground-truth paths and measured lamp errors."""
import csv
import json
from pathlib import Path
import math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/'artifacts/orbit'
summary = []
for run in ('headless', 'gui'):
    result = json.loads((OUT/run/'results.json').read_text())
    if not result.get('success'):
        raise SystemExit(f'{run} acceptance has not passed; refusing to plot an incomplete run')
    for arc in ('ccw_20deg', 'cw_40deg'):
        summary.append({'run': run, 'arc': arc,
            'actual_sweep_deg': result['measurements'][arc+'_actual_angle'],
            **result['measurements'][arc+'_radius']})
with (OUT/'summary.csv').open('w', newline='') as file:
    writer = csv.DictWriter(file, fieldnames=list(summary[0]))
    writer.writeheader()
    writer.writerows(summary)

samples = json.loads((OUT/'gui/samples.json').read_text())
fig, axes = plt.subplots(1, 2, figsize=(11, 4.5), constrained_layout=True)
colors = ['#1674bd', '#c65b22']
center = np.array([3., .6])
phi = np.linspace(math.pi-math.radians(50), math.pi+math.radians(50), 180)
axes[0].plot(center[0]+2*np.cos(phi), center[1]+2*np.sin(phi), '--', color='#999999', label='Desired radius: 2 m')
for arc, label, color in zip(('ccw_20deg', 'cw_40deg'), ('CCW 20 deg', 'CW 40 deg'), colors):
    rows = [s for s in samples if s['section'] == arc and s['state'] == 'orbiting']
    xy = np.array([[s['x'], s['y']] for s in rows])
    axes[0].plot(xy[:, 0], xy[:, 1], color=color, linewidth=2.2,
                 linestyle='--' if arc.startswith('cw_') else '-', label=label)
    axes[0].scatter(xy[0, 0], xy[0, 1], color=color, s=30)
    index = int(len(xy)*(.72 if arc.startswith('cw_') else .4))
    axes[0].annotate('', xy=xy[min(index+12, len(xy)-1)], xytext=xy[index],
                     arrowprops={'arrowstyle': '->', 'color': color, 'lw': 2})
    time = np.array([s['sim'] for s in rows])-rows[0]['sim']
    axes[1].plot(time, [s['error_deg'] for s in rows], color=color, linewidth=1.4, label=label)
entry = [s for s in samples if s['section'] == 'ccw_20deg' and s['state'] == 'approaching']
axes[0].plot([s['x'] for s in entry], [s['y'] for s in entry], ':', color='#666666', label='Radius approach')
axes[0].plot([3., 3.], [.4, .8], color='#222222', linewidth=4)
axes[0].scatter([3.], [.6], marker='+', color='black', s=70)
axes[0].annotate('Single AprilTag\nprinted face toward -X', (3., .6), xytext=(1.85, 1.3),
                 fontsize=9, arrowprops={'arrowstyle': '->', 'color': '#444444'})
axes[0].set(xlabel='World X (m)', ylabel='World Y (m)', title='Measured path (Gazebo truth)')
axes[0].set_aspect('equal', adjustable='datalim')
axes[1].set(xlabel='Simulation time within arc (s)', ylabel='Lamp-axis error (deg)',
            title='Lamp direction during circular motion', ylim=(0, None))
for ax in axes:
    ax.grid(alpha=.2)
    ax.legend(loc='best', fontsize=8)
fig.suptitle('Stage 4B: front-side arcs with continuous lamp tracking', fontsize=13)
fig.savefig(OUT/'orbit_validation.png', dpi=180)
print(json.dumps(summary, indent=2))
