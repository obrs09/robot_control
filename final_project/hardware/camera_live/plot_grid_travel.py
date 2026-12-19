"""Plot the measured displacement of each five-degree downward camera step."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.colors import LinearSegmentedColormap
import numpy as np

from grid_gallery import build_gallery, middle_frame, pose_logs


def read_steps(root, summary):
    poses = {}
    for log in pose_logs(root):
        for line in log.read_text().splitlines():
            pose = json.loads(line)
            poses[f'{log.parent.name}/{middle_frame(pose)["name"]}'] = pose
    with (root/"grid-matches.csv").open(encoding="utf-8-sig") as stream:
        pairs = {r["to_file"]: r for r in csv.DictReader(stream) if r["comparison"] == "tilt_step"}
    steps = {}
    for cell in summary["sampled"]:
        if cell["tilt_deg"] == 0:
            continue
        file = cell["file"]
        pose = poses[file]
        pair = pairs.get(file)
        if pair is None:
            continue
        live = pose["live_check"]
        if len(pose["frames"]) == 1 and live.get("reference_frame") == int(pair["from_frame"]):
            status = live["check"]
            vector = live.get("shift_px")
        else:
            status = pair["classification"]
            vector = [float(pair["dx_px"]), float(pair["dy_px"])] if pair["dx_px"] else None
        magnitude = float(np.linalg.norm(vector)) if vector is not None else None
        steps[cell["pan_deg"], cell["tilt_deg"]] = (status, magnitude)
    return steps


def render(root):
    summary = json.loads((root/"grid-summary.json").read_text())
    pans = summary["target"]["pan_relative_deg"]
    tilts = [v for v in summary["target"]["tilt_down_deg"] if v > 0]
    steps = read_steps(root, summary)
    values = np.full((len(tilts),len(pans)),np.nan)
    flagged = []
    report = []
    for i,tilt in enumerate(tilts):
        confirmed = []
        for j,pan in enumerate(pans):
            result = steps.get((pan,tilt))
            if result is None:
                continue
            state, mag = result
            if mag is not None:
                values[i,j] = mag
            if state == "moving":
                confirmed.append(mag)
            else:
                flagged.append((j,i,state in ("no_visible_travel","no_visible_motion_candidate")))
        report.append(dict(from_tilt_deg=tilt-5, to_tilt_deg=tilt, moving_columns=len(confirmed),
                           min_shift_px=round(min(confirmed),2) if confirmed else None,
                           median_shift_px=round(float(np.median(confirmed)),2) if confirmed else None,
                           max_shift_px=round(max(confirmed),2) if confirmed else None))
    with (root/"tilt-step-summary.csv").open("w",encoding="utf-8-sig",newline="") as out:
        writer = csv.DictWriter(out,fieldnames=report[0])
        writer.writeheader()
        writer.writerows(report)
    font = Path("/mnt/c/Windows/Fonts/msyh.ttc")
    if font.is_file():
        font_manager.fontManager.addfont(str(font))
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    palette = LinearSegmentedColormap.from_list("camera_travel",["#fff4ce","#91c9af","#287e7a","#133f59"])
    palette.set_bad("#e0e2e1")
    fig, ax = plt.subplots(figsize=(11.8,5.6))
    fig.subplots_adjust(left=.092,right=.87,bottom=.25,top=.82)
    limit = max(5,5*np.ceil(np.nanmax(values)/5)) if np.isfinite(values).any() else 5
    im = ax.imshow(values,aspect="auto",interpolation="none",cmap=palette,vmin=0,vmax=limit)
    ax.set_xticks(range(0,len(pans),2),labels=[str(p) for p in pans[::2]])
    ax.set_yticks(range(len(tilts)),labels=[f"{t-5} → {t}°" for t in tilts])
    ax.set_xticks(np.arange(len(pans)+1)-.5,minor=True)
    ax.set_yticks(np.arange(len(tilts)+1)-.5,minor=True)
    ax.grid(which="minor",color="white",linewidth=.55)
    ax.tick_params(which="both",length=0)
    ax.set_xlabel("水平指令角（度）"); ax.set_ylabel("低头步进")
    for j,i,still in flagged:
        ax.plot(j,i,"x" if still else "+",markersize=9,markeredgewidth=2,color="#b52213")
    right = ax.secondary_yaxis("right")
    right.set_yticks(range(len(tilts)),labels=[f'{r["median_shift_px"]:.1f}' if r["median_shift_px"] is not None else "—" for r in report])
    right.tick_params(length=0,pad=8)
    ax.text(1.012,1.018,"中位数（像素）",transform=ax.transAxes,fontsize=9,ha="left")
    fig.text(.092,.945,"不同水平角下，每低头 5° 的实际画面位移",fontsize=18,weight="bold")
    fig.text(.092,.887,"固定背景在两张原图之间移动的距离，单位为像素。角度为舵机指令值。",fontsize=11)
    bar = fig.colorbar(im,cax=fig.add_axes([.094,.095,.37,.025]),orientation="horizontal")
    bar.set_label("背景位移（像素）",fontsize=9)
    legend="灰格缺少位移数据。"
    if flagged:
        legend+="红 × 表示未见移动，红 + 表示未确认沿指令方向移动。"
    fig.text(.505,.102,legend,fontsize=9)
    fig.savefig(root/"tilt-travel-grid.png",dpi=160)
    plt.close(fig)
    build_gallery(root)
    return report


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("root",type=Path)
    render(parser.parse_args().root)
