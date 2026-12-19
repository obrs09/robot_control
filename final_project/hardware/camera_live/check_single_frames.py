"""Compare single-exposure decisions with real multi-exposure grid observations."""

import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from match_views import frame_pair, single_step, single_view


def check_archive(root, output):
    pose_for = {}
    views = {}
    rows = []
    for log in sorted(root.glob("*/poses.jsonl")):
        for line in log.read_text().splitlines():
            p = json.loads(line)
            for f in p["frames"]:
                pose_for[f'{log.parent.name}/{f["name"]}'] = p

    def view(name):
        if name not in views:
            image = cv2.imread(str(root/name), cv2.IMREAD_GRAYSCALE)
            if image is None:
                raise RuntimeError(f"Missing camera exposure: {name}")
            points = single_view(image, pose_for[name]["people"])
            views[name] = points, image.shape
        return views[name]

    def compare(kind, a, b, expected, consensus=None):
        first, shape = view(a)
        second, other_shape = view(b)
        if shape!=other_shape:
            raise ValueError("Camera resolution changed")
        result = single_step(first, second, shape, expected)
        shift = result.get("shift_px")
        error = None
        if shift and consensus is not None:
            error = round(float(np.linalg.norm(np.array(shift)-consensus)), 2)
        rows.append(dict(comparison=kind, reference=a, new_exposure=b,
                         pan_deg=pose_for[b]["pan_deg"], tilt_deg=pose_for[b]["tilt_deg"],
                         single_frame_decision=result["check"], inliers=result["inliers"],
                         dx_px=round(shift[0],2) if shift else None,
                         dy_px=round(shift[1],2) if shift else None,
                         difference_from_multiframe_px=error))

    with (root/"grid-matches.csv").open(encoding="utf-8-sig") as f:
        for step in csv.DictReader(f):
            kind=step["comparison"]
            if kind not in ("pan_neighbors","tilt_step"):
                continue
            a, b = step["from_file"], step["to_file"]
            if a not in pose_for or b not in pose_for:
                # Single-exposure runs have no independent multi-frame consensus.
                continue
            direction = np.array([1.,0.]) if kind=="pan_neighbors" else np.array([0.,-1.])
            consensus = np.array([float(step["dx_px"]),float(step["dy_px"])]) if step["dx_px"] else None
            if int(step["from_frame"])>int(step["to_frame"]):
                a,b=b,a
                direction = -direction
                if consensus is not None:
                    consensus = -consensus
            compare(kind,a,b,direction,consensus)
    for name, p in pose_for.items():
        start,end=p["frames"][0],p["frames"][-1]
        if Path(name).name==end["name"] and len(p["frames"])>1:
            compare("held_pose",Path(name).parent.as_posix()+"/"+start["name"],name,None)
    with (output/"archive-single-frame-checks.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    counts={}
    for kind in ("pan_neighbors","tilt_step","held_pose"):
        counts[kind] = dict(Counter(r["single_frame_decision"] for r in rows if r["comparison"]==kind))
    errors=[r["difference_from_multiframe_px"] for r in rows if r["difference_from_multiframe_px"] is not None]
    return dict(decisions=counts, comparisons=len(rows), median_difference_px=round(float(np.median(errors)),2))


def read_live(directory):
    rows=[json.loads(line) for line in (directory/"single-poses.jsonl").read_text().splitlines()]
    last_decision=last_frame=-1
    report=[]
    for row in rows:
        assert len(row["frames"])==1
        f=row["frames"][0]
        result=row["live_check"]
        assert last_decision<row["command_settling_start"]<f["capture"]<result["decision_monotonic"]
        if row.get("motion_started_monotonic") is not None:
            assert last_decision<row["motion_started_monotonic"]<=row["command_settling_start"]
        assert f["seq"]>last_frame and (directory/f["name"]).is_file()
        if "reference_frame" in result:
            assert result["reference_frame"]==last_frame
        last_decision, last_frame = result["decision_monotonic"], f["seq"]
        report.append(dict(phase=row["phase"],pan_deg=row["pan_deg"],tilt_deg=row["tilt_deg"],
                           frame=f["seq"], image=f["name"], decision=result.get("check","reference"),
                           shift_px=[round(x,2) for x in result.get("shift_px",[])],
                           inliers=result.get("inliers"),processing_ms=result["processing_ms"]))
    return report


def illustrate_live(directory, rows):
    start=next(r for r in rows if r["phase"]=="grid" and r["tilt_deg"]==0)
    lowered=next(r for r in rows if r["phase"]=="grid" and r["tilt_deg"]>0)
    returned=next(r for r in rows if r["phase"]=="return" and r["tilt_deg"]==0)
    selected=[start,lowered,returned]
    images=[cv2.imread(str(directory/r["image"])) for r in selected]
    gray=[cv2.cvtColor(im,cv2.COLOR_BGR2GRAY) for im in images]
    points=[single_view(im) for im in gray]
    down=frame_pair(points[0],points[1])
    up=frame_pair(points[1],points[2])
    # Join feature tracks through the very same middle exposure.
    tracks=[]
    if down is not None and up is not None:
        for a,b in zip(down[0],down[1]):
            distance=np.linalg.norm(up[0]-b,axis=1)
            j=int(np.argmin(distance))
            if distance[j]<1.0 and all(np.linalg.norm(t[0]-a)>125 for t in tracks):
                tracks.append((a,b,up[1][j]))
                if len(tracks)==5:
                    break
    scale=.48
    h,w=gray[0].shape
    width, height=round(w*scale),round(h*scale)
    gap=12
    canvas=np.full((height+150,3*width+4*gap,3),(249,248,244),np.uint8)
    def label(s,x,y,size=.56,thick=1):
        cv2.putText(canvas,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,(43,42,35),thick,cv2.LINE_AA)
    label("Live IMX708  |  One new exposure per decision",gap,30,.77,2)
    names=["Reference   tilt 0 deg",f"Down   tilt {lowered['tilt_deg']} deg","Returned   tilt 0 deg"]
    colors=[(72,201,255),(244,177,76),(143,244,95),(255,117,198),(60,156,255)]
    for i,(im,r) in enumerate(zip(images,selected)):
        x=gap+(width+gap)*i
        label(names[i],x,59,.58,2)
        thumb=cv2.resize(im,(width,height),interpolation=cv2.INTER_AREA)
        for j,track in enumerate(tracks):
            p=tuple(np.rint(track[i]*scale).astype(int))
            cv2.circle(thumb,p,9,(0,0,0),4,cv2.LINE_AA)
            cv2.circle(thumb,p,9,colors[j],2,cv2.LINE_AA)
        canvas[70:70+height,x:x+width]=thumb
        label(f"Frame {r['frame']}   |   {r['processing_ms']/1000:.2f} s",x,98+height)
        if i:
            dx,dy=r["shift_px"]
            label(f"Background shift   x {dx:+.1f} px,  y {dy:+.1f} px",x,126+height)
        else:
            label("Matching rings identify the same scene points.",x,126+height,.53)
    if not cv2.imwrite(str(directory.parent/"live-single-frames.jpg"),canvas):
        raise IOError("Could not save the live frame comparison")


def validate_stop_decisions(directory, rows):
    # Two distinct exposures taken without motion test the no-travel decision.
    a,b=rows[:2]
    if (a["pan_deg"],a["tilt_deg"])!=(b["pan_deg"],b["tilt_deg"]):
        return {}
    im=cv2.imread(str(directory/a["image"]),cv2.IMREAD_GRAYSCALE)
    still=cv2.imread(str(directory/b["image"]),cv2.IMREAD_GRAYSCALE)
    initial=single_view(im)
    expected=np.array([0.,-1.])
    stationary=single_step(initial,single_view(still),im.shape,expected)
    blank=single_view(np.full_like(im,127))
    textureless=single_step(initial,blank,im.shape,expected)
    return dict(distinct_stationary_exposures=stationary["check"],
                synthetic_uniform_exposure=textureless["check"])


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("grid",type=Path)
    parser.add_argument("live",type=Path)
    args=parser.parse_args()
    cv2.setNumThreads(4)
    cv2.setRNGSeed(657)
    measured=read_live(args.live)
    illustrate_live(args.live,measured)
    archive=check_archive(args.grid,args.live.parent)
    result=dict(live_exposures=measured, archived_exposures=archive,
                offline_stop_controls=validate_stop_decisions(args.live,measured))
    (args.live.parent/"single-frame-results.json").write_text(json.dumps(result,indent=2))
    print(json.dumps(archive))
