"""Replay the Dec 18 console trace and the available original photographs without hardware."""
import csv
import statistics
import sys
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'hardware'/'console'),str(ROOT/'hardware'/'camera_live')]
import cv2
from test_arc_camera import detection, BOXES
import person_preview as preview

src=ROOT/'outputs'/'arc_220_20261218'
dest=Path(__file__).resolve().parent
def load(path):return list(csv.DictReader(path.open(encoding="utf8")))
def write(path,keys,records):
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(keys.split())
        w.writerows(records)
raw=load(src/'arc_all.csv')
frames={int(x["frame_seq"]):x for x in raw if x["frame_seq"] and 14643<=int(x["frame_seq"])<=14661}
old=preview.TrackingInput()
arc,_=preview.make_detector("person",True,True,arc=True)
report=[]
for seq,x in frames.items():
    box=[float(x['box_'+s+'_px']) for s in ('left','top','right','bottom')]
    if seq in BOXES:assert box==detection(seq)['box']
    assert int(x['detector_size'])==old.size
    report.append([seq,old.size,arc.size,arc.input_height,round(box[3]-box[1],2)])
    old.observe(dict(box=box,score=float(x['selected_score'])),int(x['people']),(648,1152,3),30)
assert [r[1] for r in report]==[288]*4+[256]*3+[288]
write(dest/'switch_replay.csv',"frame old_width new_width new_height original_box_h",report)
print("Input profile",report)
trace=[]
for name,filename in [("original",src/'seated_live416.csv'),("candidate",dest/'candidate_acquire.csv')]:
    records=load(filename)
    gaps=[1000*(float(b['finish_s'])-float(a['capture_s'])) for a,b in zip(records,records[1:])]
    trace.append([name,len(records),sum(int(x['person_count'])>0 for x in records),statistics.median([float(x['inference_ms']) for x in records]),round(max(gaps),2),sum(x>.85*1000 for x in gaps),len(gaps)])
write(dest/'timing_comparison.csv','profile frames selected inference_ms_median max_age_before_next_ms gaps_over_850ms gaps',trace)
print("Timing",trace)
assert trace[0][-2]==22
assert trace[1][-2]==0
images=[]
prior,_=preview.make_detector("person",True,True)
for path in [src/(n+'.jpg') for n in ('seated_hi','seated_unlocked','centre','left','right')]+[dest/(n+'.jpg') for n in ('seated_check','live_compare','seated_start','seated_end','centre','left','right')]:
    image=cv2.imread(str(path))
    assert image.shape==(648,1152,3)
    framing=preview.ArcFraming()
    def det(d,img):
        return preview.filter_background(d.detect(img,score_threshold=.3),img.shape)
    def best(ps):return round(max([p['score'] for p in ps],default=0),3)
    before=det(prior,image); full=det(arc,image)
    # For stills, repeat the same input for initial profile selection only.
    for i in range(3):assert not framing.select(image,full,30)
    view=framing.prepare(image)
    def guarded(view,region):
        ps=det(arc,view)
        h,w=view.shape[:2]
        if region and any(min(l,t,w-r,h-b)<=2 for p in ps for l,t,r,b in [p['box']]):return []
        return ps
    result=framing.original(guarded(view,framing.region))
    central=guarded(image[107:540,224:928],True)
    images.append([str(path.relative_to(src.parent)),best(before),best(full),best(central),bool(framing.region),best(result)])
    if path.stem in ('left','centre','right'):assert not result
print("Still photos",images)
write(dest/'photo_replay.csv','file previous288_score full416x256_score central_score central_view final_score',images)
assert len(images)==12
assert all((r[-1]>=.30)==('seat' in r[0] or 'live_compare' in r[0]) for r in images)

# The three unpublished probe frames aren't in the recorder. Replay all
# contiguous 3-frame windows from this attempt as possible start conditions.
seqs={}
for r in load(dest/'arc_all.csv'):
    if r['row_type']=='sample' and r['base_mode']=='arc' and r['frame_seq']:
        seqs.setdefault(r['frame_seq'],r)
obs=list(seqs.values())
windows=[]
for i in range(len(obs)-2):
    group=obs[i:i+3]
    fr=preview.ArcFraming()
    hits=0
    for r in group:
        people=[]
        if r['selected_score']:
            people=[dict(box=[float(r["box_"+s+"_px"]) for s in ("left","top","right","bottom")],score=float(r["selected_score"]))]
            hits+=1
        assert not fr.select(image,people,int(r['person_percent']))
    windows.append([group[0]['frame_seq'],group[-1]['frame_seq'],hits,hits<2,bool(fr.region)])
print('3-frame windows, total / original central / final central:',len(windows),sum(r[-2] for r in windows),sum(r[-1] for r in windows))
assert len(windows)==15 and all(r[-1] for r in windows)
write(dest/'window_replay.csv','start_seq end_seq hits first_patch_central final_central',windows)
