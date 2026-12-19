"""Freeze raw YOLOX outputs once so both policies see identical pixels and scores."""
from pathlib import Path
import json,sys,cv2
here=Path(__file__).resolve().parent
root=here.parents[1]
sys.path.insert(0,str(root/"hardware/camera_live"))
from person_preview import make_detector
archive=root/"outputs/static_lamp_20261204"
det,_=make_detector("person",True,True)
files=sorted(archive.rglob("capture.json"))
frames=[]
for path in files:
    src=json.loads(path.read_text(encoding="utf-8-sig"))
    for i,stage in enumerate(src.get("stages",[src])):
        for r in stage["frames"]:
            frames.append((path.parent/r['name'],r['capture_s'],str(path.parent.relative_to(archive))+'/'+str(i)))
assert len(frames)==525
for size in [288,256,416]:
    det.set_size(size)
    data=[]
    for name,capture,stage in frames+[(root/"hardware/camera_live/results/20261120/person-live.jpg",0,"portrait")]:
        img=cv2.imread(str(name))
        assert img.shape[:2]==(648,1152)
        candidates=det.detect(img,score_threshold=.30)
        data.append(dict(file=name.relative_to(root).as_posix(),stage=stage,capture=capture,people=candidates))
    (here/f"raw_{size}.json").write_text(json.dumps(data),encoding="utf8")
    print(size,len(data)-1,sum(bool(r["people"]) for r in data[:-1]),data[-1],flush=True)
