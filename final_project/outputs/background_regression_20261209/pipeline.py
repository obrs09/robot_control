"""Run the live person loop with cached detections, a mock frame source and no devices."""
import json,sys,os,itertools
from pathlib import Path
from unittest.mock import patch
import numpy as np
here=Path(__file__).resolve().parent
root=here.parents[1]
sys.path.insert(0,str(root/"hardware/camera_live"))
import person_preview as preview
raw={k:json.loads((here/f"raw_{k}.json").read_text())[:-1] for k in (288,256,416)}
groups=[list(g) for _,g in itertools.groupby(range(525),lambda i:raw[288][i]["stage"])]
image=np.zeros((648,1152,3),dtype=np.uint8)
class Cached:
    size=288
    def set_size(self,size):self.size=size
    def detect(self,img,*,score_threshold):
        assert score_threshold==.30
        boxes=[dict(p) for p in raw[self.size][self.idx]["people"]]
        if self.flip:
            for p in boxes:
                l,t,r,b=p["box"]
                p["box"]=[1152-r,t,1152-l,b]
        if self.mix:
            boxes.append(dict(box=[468,165,620,535],score=.46))
        self.best_person_score=max((p["score"] for p in boxes),default=None)
        return boxes
def replay(ids,locked,flip,mix):
    detector=Cached()
    detector.flip=flip
    detector.mix=mix
    results=[]
    todo=iter(ids)
    def fetch(previous):
        if previous is not None:results.append(preview.latest)
        i=detector.idx=next(todo)
        return i+1,raw[288][i]["capture"],image,"fixture"
    with patch.object(preview,"latest",dict(frames=0,with_person=0)), \
         patch.object(preview,"pending_picture",None),patch.object(preview,"stop") as stop, \
         patch.object(preview,"person_thresholds",return_value=(30,30)), \
         patch.object(preview,"make_detector",return_value=(detector,None)), \
         patch.object(preview,"fetch_frame",side_effect=fetch), \
         patch.dict(os.environ,LIGHTING_LOCK_PERSON="1" if locked else "0"):
        stop.is_set.side_effect=[False]*len(ids)+[True]
        preview.detect_loop(tracking=True,boxes_only=True)
        results.append(preview.latest)
    assert len(results)==len(ids)
    for result in results:
        assert result["detector_size"]==288
        if mix:
            assert len(result["people"])==1
            p=result["people"][0]
            assert p["score"]==.46 and p["selected"]
        else:
            assert not result["people"]
    return len(results)
stats={}
for locked,flip,mix in itertools.product([False,True],repeat=3):
    key=f"{'locked' if locked else 'highest'}_{'mirrored' if flip else 'original'}_{'with_reference_box' if mix else 'empty'}"
    stats[key]=sum(replay(g,locked,flip,mix) for g in groups)
    print(key,stats[key])
(here/"pipeline.json").write_text(json.dumps(stats,indent=2),encoding="utf8")
