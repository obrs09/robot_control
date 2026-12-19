"""Use original archived exposure times, simulated camera pose and a stationary mock base."""
from pathlib import Path
import sys,json,cv2,collections
here=Path(__file__).resolve().parent
root=here.parents[1]
sys.path[:0]=[str(root/"hardware/console"),str(root/"hardware/camera_live")]
from test_manual_arc import START,LAYOUT,base_sample
from box_follow import BoxFollow
from person_preview import make_detector,TrackingInput
from person_track import SubjectTrack
cv2.setNumThreads(2)
net,_=make_detector("person",True,True)
archive=root/"outputs/static_lamp_20261204"
cache={}
def play(path,stage,policy,pct):
    f=BoxFollow()
    sizing=TrackingInput()
    track=SubjectTrack()
    first=None
    count=0
    sizes=collections.Counter()
    for i,row in enumerate(stage["frames"],1):
        stamp=row["capture_s"]
        name=path.parent/row["name"]
        key=str(name),sizing.size
        sizes[sizing.size]+=1
        if key not in cache:
            net.set_size(sizing.size)
            cache[key]=net.detect(cv2.imread(str(name)),score_threshold=.30)
        people=[dict(p) for p in cache[key]]
        if policy=="locked":
            main=track.select(people,pct,stamp)
            if main is not None:main["selected"]=True
        else:
            main=max((p for p in people if p["score"]>=pct/100),key=lambda p:p["score"],default=None)
        sizing.observe(main,len(people),(648,1152,3),pct)
        obs=dict(width=1152,height=648,people=people,person_percent=pct,fresh=True,
                 capture=stamp,sequence=i,selection=policy,track_state=track.state,track_id=track.id)
        cam=(stamp,dict(ready=True,enabled=[True,True],position=[0.,0.]))
        base=base_sample(START,stamp)
        f.update(base,cam,obs,LAYOUT,0.,stamp,0.)
        if i==1:f.request_calibration(2.,2.,1,base,stamp)
        if f.lock_id is not None:
            count+=1
            if first is None:first=str(name.relative_to(archive))
        assert f.run_id is None
    return dict(first=first,calibrated_frames=count,sizes=dict(sizes))
result={}
for policy,pct in (("highest",30),("locked",30),("highest",45),("highest",60)):
    attempts=[]
    for path in sorted(archive.rglob("capture.json")):
        src=json.loads(path.read_text(encoding="utf-8-sig"))
        for stage in src.get("stages",[src]):
            attempts.append(play(path,stage,policy,pct))
    key=f"{policy}_{pct}"
    result[key]=dict(groups=len(attempts),attempts_passing=sum(a["first"] is not None for a in attempts),
                     frames=sum(sum(a["sizes"].values()) for a in attempts),examples=[a for a in attempts if a["first"]])
    print(key,{k:v for k,v in result[key].items() if k!="examples"},flush=True)
(here/"background_calibration.json").write_text(json.dumps(result,indent=2),encoding="utf8")
