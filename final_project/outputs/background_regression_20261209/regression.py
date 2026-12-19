"""Run from hardware/console under Linux after detect.py. No device access."""
from pathlib import Path
import csv,json,sys,itertools,collections
here=Path(__file__).resolve().parent
root=here.parents[1]
sys.path[:0]=[str(root/"hardware/console"),str(root/"hardware/camera_live")]
from test_manual_arc import START,LAYOUT,base_sample
from person_preview import TrackingInput,filter_background
from person_track import SubjectTrack
from box_follow import BoxFollow
from person_view import primary_person
shape=(648,1152)
data={size:json.loads((here/f"raw_{size}.json").read_text()) for size in [288,256,416]}
results={}
def keep(people,enabled,stamp=None,previous=None):
    return filter_background(people,shape,stamp,previous) if enabled else people
fixed={}
for size,rows in data.items():
    assert len(rows)==526 and rows[-1]["stage"]=="portrait"
    assert keep(rows[-1]["people"],True)==rows[-1]["people"] and rows[-1]["people"]
    for i,r in enumerate(rows):
        assert r["file"]==data[288][i]["file"]
    after=[]
    for _,batch in itertools.groupby(rows[:-1],lambda r:r["stage"]):
        previous=None
        for r in batch:
            boxes=keep(r["people"],True,r["capture"],previous)
            top=primary_person(boxes,30)
            previous=(r["capture"],top) if top else None
            if boxes:after.append(r["file"])
    before=sum(bool(r["people"]) for r in rows[:-1])
    fixed[size]=dict(before=before,after=len(after),remaining=after,portrait_score=rows[-1]["people"][0]["score"])
results["fixed"]=fixed
print("fixed",[(k,v["before"],v["after"]) for k,v in fixed.items()])
def run(indices,locked,enabled):
    follow=BoxFollow()
    track=SubjectTrack()
    sizing=TrackingInput()
    ever=False
    selected=0
    previous=None
    for i,idx in enumerate(indices,1):
        row=data[sizing.size][idx]
        stamp=row["capture"]
        boxes=[dict(p) for p in keep(row["people"],enabled,stamp,previous)]
        if locked:
            main=track.select(boxes,30,stamp)
            if main: main["selected"]=True
        else:
            main=primary_person(boxes,30)
        selected+=int(main is not None)
        previous=(stamp,main) if main else None
        sizing.observe(main,len(boxes),shape,30)
        obs=dict(width=1152,height=648,people=boxes,person_percent=30,fresh=True,
                 capture=stamp,sequence=i,selection="locked" if locked else "highest",
                 track_state=track.state,track_id=track.id,background_rejected=len(row["people"])-len(boxes))
        cam=(stamp,dict(ready=True,enabled=[True,True],position=[0.,0.]))
        base=base_sample(START,stamp)
        follow.update(base,cam,obs,LAYOUT,0.,stamp,0.)
        if i==1:follow.request_calibration(2.,2.,1,base,stamp)
        ever |= follow.lock_id is not None
        assert follow.run_id is None
    return ever,selected
groups=[list(g) for _,g in itertools.groupby(range(525),lambda i:data[288][i]["stage"])]
assert len(groups)==59
for policy in ["highest","locked"]:
    summary={}
    for enabled in [False,True]:
        out=[run(ids,policy=="locked",enabled) for ids in groups]
        summary["after" if enabled else "before"]=dict(groups=len(groups),calibrated=sum(x[0] for x in out),selected=sum(x[1] for x in out))
    print(policy,summary)
    results[policy]=summary
    assert summary["before"]["calibrated"]==16 and summary["after"]["calibrated"]==0
def read(p):
    with p.open(encoding="utf-8-sig") as f:return list(csv.DictReader(f))
def compare(rows):
    report={}
    for enabled in [False,True]:
        tracker=SubjectTrack()
        counts=collections.Counter()
        previous=locked_previous=None
        for stamp,boxes in rows:
            people=keep(boxes,enabled,stamp,previous)
            top=primary_person(people,30)
            target=tracker.select(keep(boxes,enabled,stamp,locked_previous),30,stamp)
            previous=(stamp,top) if top else None
            locked_previous=(stamp,target) if target else None
            counts["changed_top"]+=int(top!=primary_person(boxes,30))
            counts["frames"]+=1
            counts["selected"]+=int(top is not None)
            counts["locked"]+=int(target is not None)
            counts["multi"]+=int(len(people)>1)
            counts["central_selected"]+=int(top is not None and 1152/3 <= sum(top["box"][::2])/2 <= 2*1152/3)
            counts["central_boxes"]+=sum(1152/3<=sum(p["box"][::2])/2<=2*1152/3 for p in people)
        report["after" if enabled else "before"]=dict(counts)
    return report
hist={}
for k in ["front","back","side","seated","covered","empty","dark","led"]:
    folder="experiment_DF_20261204_lowlight" if k in ["dark","led"] else "experiment_D_20261204_lights_on"
    rows=[(float(r["capture_s"]),[dict(box=p[:4],score=p[4]) for p in json.loads(r["person_candidates"])]) for r in read(root/"outputs"/folder/"raw"/(k+".csv"))]
    hist[k]=compare(rows)
    assert hist[k]["before"]["central_selected"]==hist[k]["after"]["central_selected"]
    assert hist[k]["before"]["central_boxes"]==hist[k]["after"]["central_boxes"]
    if k!="dark":assert not hist[k]["after"]["changed_top"]
for path in sorted((root/"outputs/experiment_H_20261204/raw").glob("*.json")):
    rows=[(r["stamp"],r["people"]) for r in json.loads(path.read_text(encoding="utf-8-sig"))["rows"]]
    hist["H_"+path.stem]=compare(rows)
    assert all(keep(b,True)==b for _,b in rows)
evidence=root/"outputs/follow_evidence_20261206"
def recorded(r):
    return (float(r["capture_s"]),[dict(score=float(r["detection_score"]),box=[float(r["box_"+k+"_px"]) for k in ["left","top","right","bottom"]])])
trial=[recorded(r) for r in read(evidence/"primary/04_unique_frames.csv")]
hist["trial04"]=compare(trial)
assert all(keep(b,True)==b for _,b in trial)
raw=read(next((evidence/"raw").glob("*.csv")))
samples={r["capture_s"]:r for r in raw if r["target"]=="person" and r["box_left_px"]}
removed=[]
previous=None
for r in samples.values():
    stamp,boxes=recorded(r)
    if not keep(boxes,True,stamp,previous):
        removed.append(r)
        previous=None
    else:previous=(stamp,boxes[0])
assert not any(r["follow_running_id"] for r in removed)
results["whole_log"]=dict(exposures=len(samples),removed=len(removed),by_mode=dict(collections.Counter(r["base_mode"] for r in removed)),
                           removed_during_follow=sum(bool(r["follow_running_id"]) for r in removed),
                           active_frames=sum(bool(r["follow_running_id"]) for r in samples.values()))
results["history"]=hist
for name,c in hist.items():print(name,[(k,c["before"][k],c["after"][k]) for k in ("selected","central_selected","locked","multi")])
print("log",results["whole_log"])
(here/"results.json").write_text(json.dumps(results,indent=2),encoding="utf8")
