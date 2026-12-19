"""Compare original grid photographs and export per-step image motion in preview pixels."""

import argparse
import csv
import hashlib
import itertools
import json
import math
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from match_views import features, frame_pair, match_groups, single_step, single_view
from grid_gallery import build_gallery, middle_frame, pose_logs


def prepare(log):
    directory=log.parent
    poses = []
    single=log.name=="single-poses.jsonl"
    for line in log.read_text().splitlines():
        pose = json.loads(line)
        frames = pose["frames"]
        paths = [directory / entry["name"] for entry in frames]
        images = [cv2.imread(str(path), cv2.IMREAD_GRAYSCALE) for path in paths]
        if len(images) != (1 if single else 3) or any(image is None for image in images):
            raise ValueError(f"Missing frame at {directory.name} pose {pose['index']}")
        h, w = images[0].shape
        if single:
            # Intermediate travel exposures already carry the on-board decision.
            # Only these four phases participate in the offline image pairs.
            compared=pose["phase"] in ("grid","return","start","finish")
            points=[single_view(images[0],pose["people"])] if compared else []
        else:
            mask = np.zeros((h, w), dtype=np.uint8)
            mask[8:h-8, 8:w-8] = 255
            for person in pose["people"]:
                x0, y0, x1, y1 = np.rint(person["box"]).astype(int)
                cv2.rectangle(mask, (x0-12, y0-12), (x1+12, y1+12), 0, -1)
            points=features(images,[mask]*3,max_features=1000)
        jitter = []
        for i, j in itertools.combinations(range(len(images)), 2):
            pair = frame_pair(points[i], points[j])
            if pair:
                jitter.append(float(np.linalg.norm(pair[-1])))
        pose.update(run=directory.name, points=points, width=w, height=h,
                    hashes=[hashlib.sha256(path.read_bytes()).hexdigest() for path in paths],
                    jitter=round(float(np.median(jitter)), 2) if jitter else None)
        poses.append(pose)
    return poses


def comparisons(poses):
    grid = {(p["pan_deg"], p["tilt_deg"]): p for p in poses if p["phase"] == "grid"}
    for (pan, tilt), dest in sorted(grid.items()):
        left = grid.get((pan-5, tilt))
        if left:
            yield "pan_neighbors", left, dest
        above = grid.get((pan, tilt-5))
        if above:
            yield "tilt_step", above, dest
    for pose in poses:
        if pose["phase"] == "return":
            yield "tilt_return_residual", grid[(pose["pan_deg"], 0)], pose
    if poses[0]["phase"] == "start" and poses[-1]["phase"] == "finish":
        yield "whole_run_return_residual", poses[0], poses[-1]


def compare(kind, a, b, noise, directory):
    fa,fb=middle_frame(a),middle_frame(b)
    r = dict(run=a["run"], comparison=kind, pan_from=a["pan_deg"], tilt_from=a["tilt_deg"],
             pan_to=b["pan_deg"], tilt_to=b["tilt_deg"], from_index=a["index"], to_index=b["index"],
             from_frame=fa["seq"], to_frame=fb["seq"],
             from_file=f'{a["run"]}/{fa["name"]}', to_file=f'{b["run"]}/{fb["name"]}',
             dx_px=None, dy_px=None, net_px=None, threshold_px=noise,
             agreeing_pairs=0, min_inliers=None, max_inliers=None, classification="insufficient_matches")
    if set(a["hashes"]) & set(b["hashes"]):
        r["classification"] = "repeated_image_data"
        return r
    if len(a["frames"])==len(b["frames"])==1:
        expected={"tilt_step":np.array([0.,-1.]),"pan_neighbors":np.array([1.,0.])}.get(kind)
        shape=(a["height"],a["width"])
        measured=single_step(a["points"][0],b["points"][0],shape,expected,noise)
        # Neighboring columns can be photographed minutes apart. Search for more
        # landmarks in the originals if the first match has too little coverage.
        if kind=="pan_neighbors" and measured["check"]=="insufficient_features":
            detailed=[]
            for pose,frame in ((a,fa),(b,fb)):
                original=cv2.imread(str(directory/frame["name"]),cv2.IMREAD_GRAYSCALE)
                detailed.append(single_view(original,pose["people"],max_features=2400))
            measured=single_step(detailed[0],detailed[1],shape,expected,noise)
        if "shift_px" not in measured:
            return r
        dx,dy=(round(float(v),1) for v in measured["shift_px"])
        state={"stationary":"return_within_noise","moved_while_held":"return_offset",
               "no_visible_travel":"no_visible_motion_candidate"}.get(measured["check"],measured["check"])
        r.update(dx_px=dx,dy_px=dy,net_px=round(math.hypot(dx,dy),1),agreeing_pairs=1,
                 min_inliers=measured["inliers"],max_inliers=measured["inliers"],classification=state)
        return r
    matched, best = match_groups(a["points"], b["points"])
    r.update(agreeing_pairs=matched["accepted_frame_pairs"],classification=matched["status"])
    if best is None:
        return r
    dx, dy = matched["background_dx_px"], matched["background_dy_px"]
    low, high = matched["inliers_per_pair"]
    shift = math.hypot(dx, dy)
    r.update(dx_px=dx, dy_px=dy, net_px=round(shift, 1), min_inliers=low, max_inliers=high)
    if kind.endswith("residual"):
        r["classification"] = "return_within_noise" if shift <= noise else "return_offset"
        return r
    # Near-zero estimates need landmarks spread across the view and quiet captures.
    # A wrong direction or a cross-axis drift is not the same observation as no motion.
    if shift <= noise:
        occupied = np.ptp(best[2], axis=0) / [a["width"], a["height"]]
        quiet = all(p["jitter"] is not None and p["jitter"] <= noise for p in (a, b))
        r["classification"] = ("no_visible_motion_candidate" if quiet and min(occupied)>.15
                               and high>=12 else "weak_zero_estimate")
    else:
        along = dx if kind == "pan_neighbors" else -dy
        if abs(along) <= noise:
            r["classification"] = "cross_axis_motion"
        else:
            r["classification"] = "moving" if along>0 else "opposite_motion"
    return r


def read_and_compare(log):
    directory=log.parent
    poses = prepare(log)
    valid_jitter = [p["jitter"] for p in poses if p["jitter"] is not None]
    noise = round(max(3., 3*np.median(valid_jitter)), 1) if valid_jitter else 3.
    rows = [compare(kind, a, b, noise, log.parent) for kind, a, b in comparisons(poses)]
    seqs = [f["seq"] for p in poses for f in p["frames"]]
    stamps = [f["capture"] for p in poses for f in p["frames"]]
    seq_increasing = all(a<b for a,b in zip(seqs,seqs[1:]))
    time_increasing = all(a<b for a,b in zip(stamps,stamps[1:]))
    if not seq_increasing or not time_increasing:
        raise RuntimeError(f"Non-increasing camera sequence or timestamps in {directory}")
    stats = dict(poses=len(poses), grid_cells=sum(p["phase"]=="grid" for p in poses),
                 frames=len(seqs), distinct_images=len({digest for p in poses for digest in p["hashes"]}),
                 first_frame=seqs[0], last_frame=seqs[-1], strictly_increasing_frames=seq_increasing,
                 strictly_increasing_timestamps=time_increasing, resolution=[poses[0]["width"],poses[0]["height"]],
                 motion_threshold_px=noise, median_within_pose_jitter_px=round(float(np.median(valid_jitter)),2) if valid_jitter else None,
                 cpu_temp_c=[min(p["temp_c"] for p in poses),max(p["temp_c"] for p in poses)],
                 matching_results=dict(Counter(r["classification"] for r in rows)))
    return poses, rows, stats


def render_sheet(root, grid, pans, tilts):
    # Keep signed angles readable. Wrap the wide grid into strips of 13 columns.
    strips=[pans[i:i+13] for i in range(0,len(pans),13)]
    cell_w, margin, left = 133, 12, 71
    row_heights = [[88 if any((p,t) in grid for p in subset) else 25 for t in tilts] for subset in strips]
    width = left+2*margin+cell_w*min(len(pans),13)
    sheet = np.full((106+sum(35+sum(h) for h in row_heights), width, 3), (248,248,246), np.uint8)
    def label(text, xy, size=.5, color=(45,42,35), weight=1):
        cv2.putText(sheet,text,xy,cv2.FONT_HERSHEY_SIMPLEX,size,color,weight,cv2.LINE_AA)
    label("Waveshare  |  IMX708 camera grid", (margin,31), .85, weight=2)
    label("Columns: pan relative to center.  Rows: downward tilt command.  Grey = no capture.",(margin,57),.57)
    top=75
    for subset, heights in zip(strips, row_heights):
        for j,pan in enumerate(subset):
            label(f"{pan:+d} deg",(left+margin+j*cell_w+39,top+17))
        y=top+24
        for tilt, height in zip(tilts, heights):
            label(f"{tilt} deg",(margin,y+height//2+3))
            for j,pan in enumerate(subset):
                x=left+margin+j*cell_w
                pose=grid.get((pan,tilt))
                if pose:
                    im=cv2.imread(str(root / pose["run"] / middle_frame(pose)["name"]))
                    thumb=cv2.resize(im,(cell_w-5,72),interpolation=cv2.INTER_AREA)
                    sheet[y:y+72,x:x+cell_w-5]=thumb
                else:
                    h=72 if height==88 else 20
                    cv2.rectangle(sheet,(x,y),(x+cell_w-6,y+h-1),(218,220,219),-1)
                    label("--",(x+55,y+h//2+5),.45,(125,128,125))
            y+=height
        top=y+11
    if not cv2.imwrite(str(root / "grid-contact.jpg"),sheet,[cv2.IMWRITE_JPEG_QUALITY,93]):
        raise IOError("Could not write camera contact sheet")


def target_axes(root, grid):
    target_path = root/"grid-target.json"
    if not target_path.exists():
        lo = min(p for p,_ in grid)
        hi = max(p for p,_ in grid)
        return list(range(lo,hi+1,5)), sorted({t for _,t in grid})
    spec = json.loads(target_path.read_text())
    step = spec["step_deg"]
    if step != 5:
        raise ValueError("The matching algorithm compares five-degree neighbors")
    axes = []
    for key in ("pan_relative_deg", "tilt_down_deg"):
        lo, hi = spec[key]
        if lo>hi or lo%step or hi%step:
            raise ValueError(f"Invalid grid endpoints in {key}")
        axes.append(list(range(lo,hi+1,step)))
    pans, tilts = axes
    if any(p not in pans or t not in tilts for p,t in grid):
        raise ValueError("A photographed cell falls outside the survey target")
    return pans, tilts


def export(root):
    grid, records, reports = {}, [], {}
    for log in pose_logs(root):
        directory=log.parent
        poses, rows, stats = read_and_compare(log)
        # Prefer the most recent measured photograph when the two runs overlap.
        for p in poses:
            key=(p["pan_deg"],p["tilt_deg"])
            if p["phase"]=="grid" and (key not in grid or middle_frame(grid[key])["capture"] < middle_frame(p)["capture"]):
                grid[key]=p
        records.extend(rows)
        reports[directory.name]=stats
        print(directory.name, json.dumps(stats), flush=True)
    with (root / "grid-matches.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer=csv.DictWriter(f, fieldnames=records[0].keys())
        writer.writeheader()
        writer.writerows(records)
    pans,tilts=target_axes(root,grid)
    render_sheet(root,grid,pans,tilts)
    with (root/"grid-coverage.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer=csv.writer(f)
        writer.writerow(["pan_relative_deg","tilt_down_deg","capture_status","middle_frame","original_image",
                         "live_decision","live_reference_frame","live_dx_px","live_dy_px","live_inliers",
                         "live_processing_ms","cpu_temp_c"])
        for tilt in tilts:
            for pan in pans:
                pose=grid.get((pan,tilt))
                if pose:
                    frame=middle_frame(pose)
                    live=pose["live_check"] if len(pose["frames"])==1 else {}
                    dx,dy=live.get("shift_px",("",""))
                    writer.writerow([pan,tilt,"captured",frame["seq"],f'{pose["run"]}/{frame["name"]}',
                                     live.get("check",""),live.get("reference_frame",""),
                                     round(dx,2) if dx!="" else "",round(dy,2) if dy!="" else "",
                                     live.get("inliers",""),live.get("processing_ms",""),pose["temp_c"]])
                else:
                    writer.writerow([pan,tilt,"unmeasured",*([""]*9)])
    steps={(r["run"],r["to_index"]):r["classification"] for r in records if r["comparison"]=="tilt_step"}
    columns=[]
    for pan in pans:
        trials={}
        for tilt in tilts:
            pose=grid.get((pan,tilt))
            if not tilt or pose is None:
                continue
            result=steps.get((pose["run"],pose["index"]),"insufficient_matches")
            if len(pose["frames"])==1:
                result=pose["live_check"].get("check",result)
            trials[tilt]=result
        moved=[t for t,state in trials.items() if state=="moving"]
        still=[t for t,state in trials.items() if state in ("no_visible_travel","no_visible_motion_candidate")]
        undecided=[t for t in trials if t not in moved and t not in still]
        columns.append(dict(pan_relative_deg=pan,photographed_down_deg=list(trials),
                            largest_down_step_showing_motion_deg=max(moved,default=None),
                            first_down_step_without_visible_motion_deg=min(still,default=None),
                            inconclusive_down_deg=undecided))
    with (root/"grid-columns.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=columns[0].keys())
        writer.writeheader()
        for row in columns:
            writer.writerow({k:(" ".join(map(str,v)) if isinstance(v,list) else v) for k,v in row.items()})
    summary=dict(runs=reports, grid_cells=len(grid), pan_commands_deg=sorted({p for p,_ in grid}),
                 tilt_commands_deg=sorted({t for _,t in grid}), columns=columns,
                 target=dict(pan_relative_deg=pans,tilt_down_deg=tilts,cells=len(pans)*len(tilts)),
                 sampled=[dict(pan_deg=p,tilt_deg=t,file=f'{pose["run"]}/{middle_frame(pose)["name"]}')
                          for (p,t),pose in sorted(grid.items())],
                 missing=[dict(pan_deg=p,tilt_deg=t) for t in tilts for p in pans if (p,t) not in grid])
    (root/"grid-summary.json").write_text(json.dumps(summary,indent=2))
    build_gallery(root)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("root",type=Path)
    args=parser.parse_args()
    cv2.setNumThreads(4)
    cv2.setRNGSeed(657)
    export(args.root)
