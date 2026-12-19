"""Repeat the physical trial's nominal geometry on a virtual base and compare stills."""
import sys, math, csv, json
from pathlib import Path
folder = Path(__file__).resolve().parent
root = folder.parents[2]
sys.path[:0]=[str(root/"hardware"/"console"),str(root/"hardware"/"camera_live")]
from test_arc_detour import TIGHT,simulate
from person_preview import make_detector,filter_background
import cv2
arc,trace=simulate(TIGHT,2.3)
p = arc.detour.plan
print("Simulation",arc.detour.state())
dist=min(p.obstacle_distance(r["s"],r["radius"]) for r in trace)
print("minimum axle to obstacle",dist)
with (folder/"virtual.csv").open("w",encoding="utf-8-sig",newline="") as f:
 w=csv.DictWriter(f,fieldnames=list(trace[0]))
 w.writeheader()
 w.writerows(trace)
detector, _=make_detector("person", True, True, arc=True)
output={}
for fname in ("initial","after_turn","trial_view","after26","after72"):
 img=cv2.imread(str(folder/(fname+".jpg")))
 if img is None: continue
 for which,roi in (("wide",img),("center",img[107:540,224:928])):
  raw=detector.detect(roi,score_threshold=.3)
  accepted=filter_background(raw,roi.shape)
  output[fname+"_"+which]=accepted
  print(fname,which,[(round(r['score'],3),[round(q) for q in r['box']]) for r in accepted])
(folder/"detector_replay.json").write_text(json.dumps(output,indent=2),encoding="utf-8")
