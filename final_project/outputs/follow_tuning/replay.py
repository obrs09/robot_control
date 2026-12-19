"""Offline, open-loop replay. Does not open serial, GPIO, network or camera."""
import csv
import json
from pathlib import Path
from statistics import mean, median, pstdev
import sys

root = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/"hardware/console"))
from box_follow import BoxFollow
from person_view import primary_person

def static():
    def series(name):
        path = root/"outputs/experiment_H_20261204/raw"/(name+".json")
        rows = json.loads(path.read_text(encoding="utf-8-sig"))["rows"]
        for row in rows:
            yield row["stamp"],primary_person(row["people"])["box"]
    ref = list(series("ref200"))[:2]
    scale = 2*median(b[3]-b[1] for _,b in ref)
    aspect = median((b[2]-b[0])/(b[3]-b[1]) for _,b in ref)
    for name in ("test165","test235","far235"):
        f = BoxFollow()
        truth = int(name[-3:])/100
        raw,filtered = [],[]
        rows = list(series(name))
        for i,(stamp,box) in enumerate(rows):
            base = dict(online=True,odom_epoch=1,odom_stamp=stamp,odom_mm=[0,0],heading_deg=0,requested_wheels=[0,0])
            obs = dict(fresh=True,capture=stamp,sequence=i,width=1152,height=648,people=[dict(box=box,score=1.)])
            cam = stamp,dict(position=[0.,-17.],ready=True,enabled=[True,True])
            f.base_pose(base,stamp)
            if i==0:
                f.scale,f.aspect,f.lock_id = scale,aspect,1
            f.update(base,cam,obs,layout,0.,stamp,0.)
            if f.lock_id is None:
                assert name=="far235" and "边缘" in f.problem, f.problem
                continue
            raw.append(f.estimate)
            filtered.append(f.filtered())
        print(name,len(raw),"/",len(rows))
        for label,values in (("raw",raw),("filtered",filtered)):
            if values:
                print(label,"MAE_cm",round(100*mean(abs(x-truth) for x in values),3),
                      "SD_cm",round(100*pstdev(values),3))

def trial():
    path = next((root/"outputs/experiment_review_20261206/raw").glob("20261206T203141Z-*.csv"))
    with path.open(encoding="utf-8-sig") as stream:
        rows = [r for r in csv.DictReader(stream) if r["row_type"]=="sample"]
    start = next(float(r["elapsed_s"]) for r in rows if r["follow_running_id"]=="7")
    f = BoxFollow()
    f.goal = 1.5
    seen,trace = set(),[]
    # Seed pose history before the first active sample. The old scale is
    # reconstructed once from its rounded estimate, never from later frames.
    for r in rows:
        t = float(r["elapsed_s"])-start
        if not -1.4<t<15: continue
        now = float(r["monotonic_s"])
        base = dict(online=True,odom_epoch=int(r["odom_epoch"]),odom_stamp=float(r["odom_stamp_s"]),
                    odom_mm=[int(r["odom_"+k+"_mm"]) for k in "xy"],heading_deg=float(r["heading_deg"]),
                    requested_wheels=[0,0])
        pos = [float(r["camera_"+k+"_cmd_deg"]) for k in ("pan","tilt")]
        cam = float(r["camera_sample_s"]),dict(position=pos,ready=True,enabled=[True,True])
        if t<0:
            f.base_pose(base,now)
            f.camera_history.append((cam[0],pos))
            continue
        if r["follow_running_id"]!="7": break
        box = [float(r["box_"+k+"_px"]) for k in ("left","top","right","bottom")]
        obs = dict(capture=float(r["capture_s"]),sequence=int(r["frame_seq"]),fresh=True,person_percent=30,
                   width=1152,height=648,people=[dict(box=box,score=float(r["detection_score"]))])
        if not trace:
            f.scale = float(r["follow_estimated_m"])*(box[3]-box[1])
            f.aspect = (box[2]-box[0])/(box[3]-box[1])
            f.lock_id = 7
        f.update(base,cam,obs,layout,0.,now,0.)
        if f.lock_id is None:
            print("would stop at",round(t,2),f.problem)
            break
        seen.add(obs["capture"])
        wheels = f.drive_motion(now)
        f.closing = wheels!=(0,0)
        trace.append((t,float(r["follow_estimated_m"]),f.estimate,f.filtered(),wheels,f.ranging.quality))
    print("trial04 rows",len(trace),"exposures",len(seen),"reduced",sum(r[5]=="reduced" for r in trace))
    for label,key in (("logged",1),("reconstructed",2),("filtered",3)):
        print(label,"peak_m",round(max(r[key] for r in trace),3),"end_m",round(trace[-1][key],3),
              "first_above_1.68_s",round(next(r[0] for r in trace if r[key]>1.68),3))
    print("new_first_nonzero_request_s",round(next(r[0] for r in trace if any(r[4])),3),
          "new_max_abs_mm_s",max(max(map(abs,r[4])) for r in trace))

layout = {"tracking_calibration":{"size_px":[1152,648],"matrix":[[8.3,-.06],[.82,-9.18]]}}
if __name__=="__main__":
    static()
    trial()
