"""Replay already recorded boxes and lamp backgrounds. No device configuration or I/O."""
import csv
from collections import Counter
import json
from pathlib import Path
import sys
import cv2

here=Path(__file__).resolve().parent
root=here.parents[1]
sys.path.insert(0,str(root/"hardware/camera_live"))
from person_preview import TrackingInput,make_detector
from person_track import SubjectTrack

def policy(rows,cutoff=30):
    # Each recording has its own clock. Boxes are frozen; this tests the
    # decision logic only, not the detector at the newly selected resolution.
    choices=[]
    track=SubjectTrack()
    highest=0
    locked=0
    subjects=0
    states=Counter()
    sizing=TrackingInput()
    old_stable=0
    old=[]
    last=-1
    for stamp,people in rows:
        if stamp<=last:continue
        last=stamp
        candidates=[p for p in people if p["score"]>=.30]
        main=max((p for p in candidates if p["score"]>=cutoff/100),key=lambda p:p["score"],default=None)
        matched=track.select(candidates,cutoff,stamp)
        states[track.state]+=1
        highest+=int(main is not None)
        locked+=int(matched is not None)
        subjects+=int(len(candidates)>1)
        choices.append(sizing.size)
        sizing.observe(main,len(candidates),(648,1152,3),cutoff)
        old.append(256 if old_stable>=3 else 288)
        eligible=False
        if main and len(candidates)==1 and main["score"]>=max(.60,cutoff/100+.05):
            l,t,r,b=main["box"]
            eligible=b-t>=.32*648 and min(l,t,1152-r,648-b)>8
        old_stable=old_stable+1 if eligible else 0
    switches=lambda seq:sum(a!=b for a,b in zip(seq,seq[1:]))
    return dict(n=len(choices),multi=subjects,highest=highest,locked=locked,states=dict(states),
                previous_switches=switches(old),new_switches=switches(choices),fast=choices.count(256))

out={}
raw=root/"outputs/experiment_D_20261204_lights_on/raw"
low=root/"outputs/experiment_DF_20261204_lowlight/raw"
for path in [*(raw/f"{k}.csv" for k in ["front","back","side","covered","seated","empty"]),low/"dark.csv",low/"led.csv"]:
    with path.open(encoding="utf-8-sig") as f:
        rows=[(float(r["capture_s"]),[dict(box=p[:4],score=p[4]) for p in json.loads(r["person_candidates"])]) for r in csv.DictReader(f)]
    out["D_"+path.stem]=policy(rows)
for path in (root/"outputs/experiment_H_20261204/raw").glob("*.json"):
    rows=json.loads(path.read_text(encoding="utf-8-sig"))["rows"]
    out["H_"+path.stem]=policy([(r["stamp"],r["people"]) for r in rows])
with (root/"outputs/follow_evidence_20261206/primary/04_unique_frames.csv").open(encoding="utf-8-sig") as f:
    out["Trial04"]=policy([(float(r["capture_s"]),[dict(score=float(r["detection_score"]),
                       box=[float(r["box_"+name+"_px"]) for name in ("left","top","right","bottom")])]) for r in csv.DictReader(f)])
print("HISTORY",json.dumps(out),flush=True)
(here/"box_replay.json").write_text(json.dumps(out,indent=2))
src=root/"outputs/static_lamp_20261204"
groups=["background_01","background_02","led_on_01","tilt_sweep_01","tilt_sweep_02",
        "experiment_B/raw","experiment_B/raw_02","experiment_C/raw"]
net,_=make_detector("person",True,True)
background={}
for size in (288,256):
    net.set_size(size)
    group_results={}
    for group in groups:
        scores=[]
        positives=[]
        for path in sorted((src/group).glob("*.jpg")):
            frame=cv2.imread(str(path))
            assert frame is not None
            candidates=net.detect(frame,score_threshold=.30)
            scores.append(net.best_person_score or 0)
            if candidates:
                positives.append(path.name)
        group_results[group]=dict(frames=len(scores),with_detection=len(positives),max_score=round(max(scores),4),hits=positives)
    background[size]=group_results
    print(size,"lamp frames",sum(g["frames"] for g in group_results.values()),"flagged",
        sum(g["with_detection"] for g in group_results.values()),"max_score",max(g["max_score"] for g in group_results.values()),flush=True)
(here/"lamp_backgrounds.json").write_text(json.dumps(background,indent=2))
