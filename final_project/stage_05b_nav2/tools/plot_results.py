"""Plot independent simulation measurements; never used by robot nodes."""
import json
import math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parents[1]
for folder in ('headless', 'gui'):
    out = ROOT/'artifacts'/folder
    if not (out/'samples.json').exists():
        continue
    samples = json.loads((out/'samples.json').read_text())
    phases = ['obstructed_arc', 'clear_return', 'dynamic_obstacle']
    fig, axes = plt.subplots(1, 3, figsize=(15, 5), constrained_layout=True)
    for ax, phase in zip(axes, phases):
        rows = [s for s in samples if s['phase'] == phase]
        if not rows:
            continue
        theta = np.linspace(math.radians(-42), math.radians(42), 300)
        ax.plot(3.-2*np.cos(theta), -1.4-2*np.sin(theta), '--', color='#94a3b8', label='Nominal 2 m arc')
        ax.plot([s['x'] for s in rows], [s['y'] for s in rows], color='#0284c7', label='Actual base trajectory')
        ax.scatter([rows[0]['x']], [rows[0]['y']], color='#16a34a', label='Start')
        ax.scatter([rows[-1]['x']], [rows[-1]['y']], color='#dc2626', marker='x', label='End')
        ax.scatter([3.], [-1.4], marker='*', s=90, color='black', label='AprilTag')
        if phase != 'clear_return':
            angle = 0. if phase == 'obstructed_arc' else math.radians(5)
            ox, oy = 3.-2*math.cos(angle), -1.4-2*math.sin(angle)
            ax.add_patch(Rectangle((ox-.15, oy-.15), .30, .30, color='#f97316'))
        ax.set(title=phase.replace('_', ' ').title(), xlabel='World x (m)', ylabel='World y (m)', aspect='equal')
        ax.grid(alpha=.2)
        ax.legend(fontsize=7)
    fig.savefig(out/'trajectories.png', dpi=160)
    plt.close(fig)
    fig, axes = plt.subplots(2, 1, figsize=(11, 6), constrained_layout=True)
    for phase in phases:
        rows = [s for s in samples if s['phase'] == phase]
        if not rows:
            continue
        t = np.array([s['sim'] for s in rows])-rows[0]['sim']
        axes[0].plot(t, [s['beam_deg'] for s in rows], label=phase)
        axes[1].plot(t, [s['radius_m'] for s in rows], label=phase)
    axes[0].set(ylabel='True lamp pointing error (deg)')
    axes[1].set(xlabel='Simulation seconds within phase', ylabel='True target distance (m)')
    for ax in axes:
        ax.grid(alpha=.2)
        ax.legend()
    fig.savefig(out/'tracking.png', dpi=160)
    plt.close(fig)
