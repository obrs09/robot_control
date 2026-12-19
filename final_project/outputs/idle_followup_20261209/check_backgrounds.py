"""Reject/accept the highest detection on archived lighting frames, using deployed box checks."""
from pathlib import Path
from collections import Counter
import json,sys,statistics
import cv2
here=Path(__file__).resolve().parent
root=here.parents[1]
sys.path[:0]=[str(root/"hardware/camera_live"),str(root/"hardware/console")]
from person_preview import make_detector
from box_follow import BoxFollow
from person_view import WaitingExposure
det,_=make_detector("person",True,True)
layout={"tracking_calibration":{"size_px":[1152,648],"matrix":[[8.3,-.06],[.82,-9.18]]}}
report={}
for size,groups in json.loads((here/"lamp_backgrounds.json").read_text()).items():
    det.set_size(int(size))
    rows=[]
    for group,g in groups.items():
        for name in g["hits"]:
            path=root/"outputs/static_lamp_20261204"/group/name
            image=cv2.imread(str(path))
            h,w=image.shape[:2]
            boxes=det.detect(image,score_threshold=.30)
            best=max(boxes,key=lambda b:b["score"])
            x0,y0,x1,y1=best["box"]
            obs=dict(width=w,height=h,capture=1.,sequence=1,people=boxes,person_percent=30,fresh=True)
            f=BoxFollow()
            f.stationary=True
            try:
                s=f._observe(obs,layout,0.,1.,0.)
                verdict="eligible" if s else "missing"
            except (ValueError,WaitingExposure) as e:
                verdict=str(e)
            rows.append(dict(name=group+"/"+name,box=best["box"],score=best["score"],verdict=verdict,center=(x0+x1)/(2*w)))
    top=max(rows,key=lambda r:r["score"])
    report[size]=dict(total=len(rows),score45=sum(r["score"]>=.45 for r in rows),verdict=dict(Counter(r["verdict"] for r in rows)),
        median_box=[round(statistics.median(r["box"][i] for r in rows),2) for i in range(4)],
        right=sum(r["center"]>.67 for r in rows),high=top,
        eligible=[r for r in rows if r["verdict"]=="eligible"])
    print(size,{k:v for k,v in report[size].items() if k!="eligible"},flush=True)
(here/"background_boxes.json").write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding="utf-8")
