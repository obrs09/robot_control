"""Replay a project image on a Pi using a private frame slot and no hardware APIs."""
import os,sys,numpy as np,cv2,tempfile,statistics,math,threading,collections,subprocess,time,hashlib,csv,io,json
from pathlib import Path
os.nice(8)
sys.path.insert(0,str(Path.home()/".local/share/roomba-camera"))
if os.environ["TEST_SOURCE"]=="candidate":
    sys.path.insert(0,str(Path.cwd()))
import person_preview as vision
from latest_frame import FrameWriter
def no_camera(*a,**kw):raise RuntimeError("Live camera disabled in test")
vision.urlopen=no_camera
vision.motion_state=lambda:None
def temperature():
    return float(Path("/sys/class/thermal/thermal_zone0/temp").read_text())/1000
def health():
    return dict(c=temperature(),throttled=subprocess.check_output(["vcgencmd","get_throttled"],text=True).strip().split("=")[1],
        rss_kb=int(Path("/proc/self/status").read_text().split("VmRSS:")[1].split()[0]))
def summary(xs):
    return dict(median_ms=round(statistics.median(xs),2),p95_ms=round(sorted(xs)[math.ceil(.95*len(xs))-1],2))
img=cv2.imread("person-live.jpg")
assert img is not None
def check():
    # Reading the recorder tail does not extend the console's UART viewer timer.
    p=Path.home()/".local/state/lighting-console/experiments"/(os.environ["IDLE_ID"]+"_T01_LINK_ABA.csv.part")
    if not p.is_file() or time.time()-p.stat().st_mtime>8:raise RuntimeError("idle recording unavailable")
    with p.open("rb") as src:
        fields=src.readline().decode("utf-8-sig").strip().split(",")
        src.seek(max(src.tell(),p.stat().st_size-12000))
        rows=[dict(zip(fields,r)) for r in csv.reader(io.StringIO(src.read().decode("utf-8",errors="replace"))) if len(r)==len(fields)]
    x=next(r for r in reversed(rows) if r["row_type"]=="sample")
    assert x["control_held"]=="0" and x["vision_mode"]=="off" and x["lift_direction"]=="0" and not x["base_direction"]
    assert all(x[h+"_"+a+"_enabled"]=="0" for h in ("camera","lamp") for a in ("pan","tilt"))
    assert temperature()<72
    return float(x["elapsed_s"])
report=dict(input_px=list(img.shape[:2][::-1]),start=health(),cv=cv2.__version__,backend="OpenCV CPU",source="20261120/person-live.jpg",version=os.environ["TEST_SOURCE"],sha256=hashlib.sha256(Path(vision.__file__).read_bytes()).hexdigest(),start_in_idle_s=check())
duration=float(os.environ["VISION_SECONDS"])
measure=[]
with tempfile.TemporaryDirectory(dir="/run/user/"+str(os.getuid())) as folder:
    path=Path(folder)/"offline.bgr"
    os.environ["LIGHTING_FRAME_PATH"]=str(path)
    os.environ["LIGHTING_LOCK_PERSON"]="1"
    os.environ.pop("LIGHTING_PERSON_CONFIDENCE_FILE",None)
    w=FrameWriter(path)
    records=[]
    count=[0]
    def produce():
        t=time.monotonic()
        while not vision.stop.is_set():
            count[0]+=1
            w.publish(count[0],time.monotonic(),img)
            t+=1/12.6
            vision.stop.wait(max(0,t-time.monotonic()))
    t1=threading.Thread(target=produce,daemon=True)
    t2=threading.Thread(target=vision.preview_loop,daemon=True)
    t3=threading.Thread(target=vision.detect_loop,args=("person",True,True),daemon=True)
    t1.start()
    try:
        for i in range(100):
            if path.exists() and path.stat().st_size>24:break
            time.sleep(.01)
        t2.start();t3.start()
        begin=time.monotonic();last=0;heartbeat=begin
        while time.monotonic()-begin<duration:
            with vision.changed:
                vision.changed.wait_for(lambda:vision.latest["frames"]>last,timeout=.55)
                d=vision.latest.copy()
            if d["frames"]>last:
                last=d["frames"]
                records.append((time.monotonic()-begin,d))
            if time.monotonic()-heartbeat>2:
                check();heartbeat=time.monotonic()
                if not measure or heartbeat-begin-measure[-1]["t"]>=9:
                    measure.append(dict(t=round(heartbeat-begin,2),**health(),frames=last))
                    if len(measure)%3==1:print("progress",report["version"],measure[-1],file=sys.stderr,flush=True)
    finally:
        vision.stop.set()
        with vision.changed:vision.changed.notify_all()
        for t in [t1,t2,t3]:
            if t.ident:t.join(3)
        w.close()
    assert len(records)>6
    steady=[(a,d) for a,d in records if a>=3]
    report["loop"]=dict(pacing_fps=12.6,source_frames=count[0],detections=len(records),steady_count=len(steady),
        first_sizes=[d["detector_size"] for a,d in records[:6]],sizes=dict(collections.Counter(d["detector_size"] for a,d in steady)),
        preview_ready=vision.picture is not None,transports=dict(collections.Counter(d["frame_transport"] for a,d in steady)),
        track=dict(collections.Counter(d["track_state"] for a,d in steady)),
        fps=round((len(steady)-1)/(steady[-1][0]-steady[0][0]),2),
        fetch=summary([d["fetch_ms"] for a,d in steady]),age=summary([d["result_age_ms"] for a,d in steady]),
        inference=summary([d["inference_ms"] for a,d in steady]))
report["end"]=health()
report["health"]=measure
report["end_in_idle_s"]=check()
report["switches"]=sum(a[1]["detector_size"]!=b[1]["detector_size"] for a,b in zip(records,records[1:]))
report["steady_switches"]=sum(a[1]["detector_size"]!=b[1]["detector_size"] for a,b in zip(steady,steady[1:]))
report["seq_backwards"]=sum(a[1]["sequence"]>=b[1]["sequence"] for a,b in zip(records,records[1:]))
report["last_detection"]=last
report["last_preview"]=vision.picture[0] if vision.picture else None
report["max_c"]=max(r["c"] for r in measure)
report["sampled_throttling"]=sorted({r["throttled"] for r in measure})
print(json.dumps(report))
