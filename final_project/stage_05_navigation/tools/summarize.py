"""Create a figure and compact report from completed acceptance recordings."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parents[1]
summary = {}
for mode in ('headless', 'gui'):
    folder = root/'artifacts'/mode
    if not (folder/'results.json').exists():
        continue
    result = json.loads((folder/'results.json').read_text())
    rows = json.loads((folder/'samples.json').read_text())
    arc = [r for r in rows if r['phase'] == 'obstructed_arc']
    if not arc:
        continue
    moving = [r for r in arc if abs(r['output_v']) > .01 or abs(r['output_w']) > .03]
    summary[mode] = dict(success=result['success'], passed=result['passed'], failed=result['failed'],
        scan_hz=result['measurements'].get('scan_frequency'),
        wall_range_m=result['measurements'].get('known_wall_range'),
        minimum_obstructed_arc_gap_m=min(r['gap_m'] for r in arc),
        maximum_moving_beam_error_deg=max(r['beam_deg'] for r in moving),
        slow_samples=sum(r['state'] == 'slowing' for r in arc),
        stopped_beam_error_deg=result['measurements'].get('stopped_lamp_tracks'),
        clear_arc_beam_error_deg=result['measurements'].get('clear_arc_lamp_accuracy'))
    t = np.array([r['sim'] for r in arc]); t -= t[0]
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, layout='constrained')
    axes[0].plot(t, [r['input_v'] for r in arc], '--', color='#8b939b', label='Requested linear speed')
    axes[0].plot(t, [r['output_v'] for r in arc], color='#007b80', label='Protected linear speed')
    axes[0].set_ylabel('Speed (m/s)'); axes[0].legend(loc='upper right')
    axes[1].plot(t, [r['gap_m'] for r in arc], color='#cc7a12', label='Independent ground-truth footprint clearance')
    axes[1].axhline(.15, color='#ac302c', linestyle=':', label='Base stand-off (excludes speed margin)')
    axes[1].set_ylabel('Clearance (m)'); axes[1].legend(loc='upper right')
    axes[2].plot(t, [r['beam_deg'] for r in arc], color='#7554aa', label='Independent lamp pointing error')
    axes[2].set_ylabel('Error (degrees)'); axes[2].set_xlabel('Time since arc request (simulation seconds)')
    axes[2].legend(loc='upper right')
    for ax in axes:
        ax.grid(alpha=.2)
        stopped = [i for i, r in enumerate(arc) if r['state'] == 'stopped']
        if stopped:
            ax.axvline(t[stopped[0]], color='#ac302c', alpha=.7)
    fig.suptitle(f'Stage 5A — obstacle stop with continued lamp tracking ({mode})')
    fig.savefig(folder/'obstacle_stop.png', dpi=160)
    plt.close(fig)
(root/'artifacts/summary.json').write_text(json.dumps(summary, indent=2))
print(json.dumps(summary, indent=2))
