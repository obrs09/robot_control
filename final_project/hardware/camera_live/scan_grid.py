"""Photograph a five-degree grid inside the supplied cable-clearance envelope.

The camera can check scene movement but cannot measure ribbon tension.
"""
import argparse
import fcntl
import json
from pathlib import Path
import signal
import subprocess
import time
from urllib.request import urlopen

import cv2
import numpy as np

from gimbal_trial import CALIBRATION, DIRECTORY, RANGE_FILE, Waveshare
from range_test import image_check


def status(port):
    with urlopen(f"http://127.0.0.1:{port}/status",timeout=2) as remote:
        return json.load(remote)


def capture(directory, index, pan, tilt, phase, count=3):
    ready=time.monotonic()+.48
    time.sleep(.48)
    deadline=ready+4
    frames=[]
    last=ready-.15
    gray=None
    while len(frames)<count:
        if time.monotonic()>deadline:
            raise RuntimeError("Camera did not supply the required fresh frames at this pose")
        with urlopen("http://127.0.0.1:8765/frame.jpg",timeout=2) as response:
            seq=int(response.headers["X-Frame-Id"])
            stamp=float(response.headers["X-Capture-Monotonic"])
            data=response.read()
        if stamp>=last+.15 and stamp>=ready and (not frames or seq!=frames[-1]["seq"]):
            name=f"{index:03d}_pan{pan:+03d}_tilt{tilt:02d}_{phase}_{len(frames)+1}.jpg"
            (directory/name).write_bytes(data)
            frames.append(dict(name=name,seq=seq,capture=stamp))
            last=stamp
            if len(frames)==1+count//2:
                gray=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_GRAYSCALE)
        if len(frames)<count:
            time.sleep(.055)
    cam,det=status(8765),status(8766)
    aligned=det.get("fresh") and ready-.12<=det.get("capture",0)<=last+.5
    return dict(frames=frames,focus=cam.get("focus"),lens_position=cam.get("position"),
                people=det.get("people",[]) if aligned else [],person_sample_aligned=bool(aligned)),gray


def single_frame_route(columns):
    """Yield every intermediate 5-degree position, including the way home."""
    pan=0
    yield 0,0,"start"
    for target,maximum in columns:
        if pan==target:
            yield pan,0,"grid"
        else:
            step=5 if target>pan else -5
            for pan in range(pan+step,target+step,step):
                yield pan,0,"grid" if pan==target else "travel"
        for tilt in range(5,maximum+1,5):
            yield pan,tilt,"grid"
        for tilt in range(maximum-5,-1,-5):
            yield pan,tilt,"return" if tilt==0 else "return_step"
    if pan!=0:
        step=-5 if pan>0 else 5
        for pan in range(pan+step,step,step):
            yield pan,0,"home_step"
    yield 0,0,"finish"


def run_grid(board,columns,directory,park_tilt=False,single_frame=False):
    if single_frame:
        from match_views import single_view, single_step
    config=json.loads(RANGE_FILE.read_text())
    if config["pan_zero_deg"]!=90 or not config["operator_tilt_hold"] or config["limits"]!=[180,0]:
        raise RuntimeError("Unexpected starting gimbal configuration")
    if (board.position[0]!=90 or not (board.read(9)&16 and board.read(13)&16)
            or board.read(8)!=(board.ticks(0)&255)):
        raise RuntimeError("Expected tilt parked at 0 and pan parked at the new 90-degree middle")
    sensitivity=np.array(json.loads(CALIBRATION.read_text())["matrix"])
    start=time.monotonic()
    current_tilt=0
    # This isolated S0 test never changes the parked/ribbon settings for the tracker.
    def tilt_to(value,ceiling):
        nonlocal current_tilt
        if not (0<=value<=ceiling):
            raise ValueError("Tilt request exceeds the supplied clearance for this column")
        sign=1 if value>=current_tilt else -1
        steps=range(current_tilt+sign,value+sign,sign) if value!=current_tilt else (value,)
        for angle in steps:
            ticks=board.ticks(angle)
            board.write(6,0,0,ticks&255,ticks>>8)
            current_tilt=angle
            time.sleep(.16)

    board.phase="GRID"
    board.enable()
    if not park_tilt:
        tilt_to(0,0)
    ix=0
    log_name="single-poses.jsonl" if single_frame else "poses.jsonl"
    with (directory/log_name).open("x",buffering=1) as log:
        def take(pan,angle,phase,previous=None,axis=1,direction=1,motion_started=None):
            nonlocal ix
            commanded=time.monotonic()
            actual=[]
            for ch,deg in [(1,90+pan),(0,angle)]:
                lo,hi=board.read(8+4*ch),board.read(9+4*ch)
                actual.append(lo+256*(hi&15))
                expect_off=park_tilt and ch==0
                if actual[-1]!=board.ticks(deg) or bool(hi&16)!=expect_off:
                    raise RuntimeError("PWM readback mismatch")
            result,gray=capture(directory,ix,pan,angle,phase,1 if single_frame else 3)
            ix+=1
            checks={}
            view=gray
            if single_frame:
                started=time.monotonic()
                points=single_view(gray,result["people"])
                seq=result["frames"][0]["seq"]
                view=(seq,points)
                if previous is not None:
                    previous_seq, previous_points=previous
                    if seq<=previous_seq:
                        raise RuntimeError("Camera repeated an earlier exposure")
                    expected=direction*sensitivity[:,axis] if direction else None
                    checks=single_step(previous_points,points,gray.shape,expected)
                    checks["reference_frame"]=previous_seq
                checks["processing_ms"]=round((time.monotonic()-started)*1000)
                checks["decision_monotonic"]=time.monotonic()
            elif previous is not None:
                reduced=lambda im:cv2.resize(im,None,fx=.5,fy=.5,interpolation=cv2.INTER_AREA)
                checks=image_check(reduced(previous),reduced(gray),axis,5,direction*sensitivity)
            flags=int(subprocess.check_output(["vcgencmd","get_throttled"],text=True).strip().split("=")[1],16)
            row=dict(index=ix-1,t_s=round(time.monotonic()-start,2),pan_deg=pan,tilt_deg=angle,
                     phase=phase,pwm_ticks=actual,tilt_pwm_on=not park_tilt,flags=hex(flags),live_check=checks,
                     motion_started_monotonic=motion_started,command_settling_start=commanded,
                     temp_c=int(Path("/sys/class/thermal/thermal_zone0/temp").read_text())/1000,**result)
            log.write(json.dumps(row)+"\n")
            print(pan,angle,phase,checks.get("check",""),flush=True)
            if flags&1:
                raise RuntimeError("Current undervoltage")
            return view,checks.get("check")

        if single_frame:
            ceilings=dict(columns)
            previous=None
            last_pan=last_tilt=0
            for pan,tilt,phase in single_frame_route(columns):
                start_move=time.monotonic()
                dp,dt=pan-last_pan,tilt-last_tilt
                if dp:
                    board.ramp([90+pan,0])
                if dt:
                    tilt_to(tilt,ceilings[pan])
                board.phase=f"GRID TILT {tilt}"
                board.publish(True)
                axis=0 if dp else 1
                sign=int(np.sign(dp or dt))
                view,check=take(pan,tilt,phase,previous,axis,sign,motion_started=start_move)
                expected="moving" if sign else "stationary"
                if previous is not None and check!=expected:
                    raise RuntimeError(f"Stopped at ({pan}, {tilt}) after image decision: {check}")
                previous=view
                last_pan,last_tilt=pan,tilt
            return

        last_gray,_=take(0,0,"start")
        last_pan=0
        stopped_sides=set()
        for pan,maximum in columns:
            if current_tilt:
                raise RuntimeError("Tilt must be zero when moving between columns")
            side=int(np.sign(pan))
            if side in stopped_sides:
                continue
            if park_tilt and pan*last_pan<0:
                board.ramp([90,0])
                last_gray,_=take(0,0,"cross_center")
                last_pan=0
            board.ramp([90+pan,0])
            board.phase="GRID TILT 0"
            board.publish(True)
            adjacent=park_tilt and abs(pan-last_pan)==5
            reference=last_gray if adjacent else None
            direction=1 if pan>=last_pan else -1
            previous,check=take(pan,0,"grid",reference,axis=0,direction=direction)
            if adjacent and check in ("no_visible_travel","inconsistent_direction"):
                previous,check=take(pan,0,"recheck",reference,axis=0,direction=direction)
                if check in ("no_visible_travel","inconsistent_direction"):
                    stopped_sides.add(side)
            last_gray,last_pan=previous,pan
            for angle in range(5,maximum+1,5):
                board.phase=f"GRID TILT {angle}"
                board.publish(True)
                tilt_to(angle,maximum)
                reference=previous
                previous,check=take(pan,angle,"grid",reference)
                if check!="moving" and angle<maximum:
                    previous,check=take(pan,angle,"recheck",reference)
                    if check!="moving":
                        break
            if current_tilt:
                tilt_to(0,maximum)
                board.phase="GRID TILT 0"
                board.publish(True)
                take(pan,0,"return")
        board.ramp([90,0])
        take(0,0,"finish")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--plan",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    plan=json.loads(args.plan.read_text())
    columns=[(int(c["pan"]),int(c["max_tilt"])) for c in plan["columns"]]
    park_tilt=plan.get("tilt_pwm_off",False)
    if park_tilt and any(t for _,t in columns):
        raise ValueError("A parked tilt channel cannot run a pitch step")
    if (not columns or len({p for p,_ in columns})!=len(columns)
            or any(abs(p)>90 or not 0<=t<=90 or p%5 or t%5 for p,t in columns)):
        raise ValueError("Expected unique five-degree columns within the physical travel")
    args.output.mkdir(exist_ok=False)
    (args.output/"plan.json").write_text(json.dumps(plan,indent=2))
    cv2.setNumThreads(1)
    def stop(*_):
        raise KeyboardInterrupt("Operator stop")
    signal.signal(signal.SIGTERM,stop)
    signal.signal(signal.SIGINT,stop)
    with (DIRECTORY/"waveshare-camera.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        board=Waveshare((180,0))
        try:
            run_grid(board,columns,args.output,park_tilt,plan.get("single_frame",False))
        finally:
            board.release()
