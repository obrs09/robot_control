"""Bounded Waveshare S1/S0 visual servo test with the real CSI image."""
import argparse
from contextlib import closing
import fcntl
import json
import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import signal
import subprocess
import time
from urllib.request import urlopen

import cv2
import numpy as np

from person_preview import camera_frame


from gimbal_runtime import CHANNELS, DIRECTORY, RANGE_FILE, VIEW_FILE, ImageCentering, Waveshare

CALIBRATION = DIRECTORY / "waveshare-camera-axes.json"
LOG = DIRECTORY / "waveshare-follow.jsonl"


def still():
    # Discard frames acquired before the servo settled.
    settled = time.monotonic() + .45
    time.sleep(.45)
    for _ in range(15):
        _, stamp, image = camera_frame()
        if stamp >= settled:
            return cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        time.sleep(.06)
    raise RuntimeError("Camera not supplying fresh calibration frames")


def displacement(first, second):
    h, w = first.shape
    mask = np.full(first.shape, 255, np.uint8)
    mask[h//3:2*h//3, w//3:2*w//3] = 0
    points = cv2.goodFeaturesToTrack(first, 260, .013, 12, mask=mask)
    if points is None or len(points) < 20:
        raise ValueError("Too little texture for a direction check")
    tracked, valid, _ = cv2.calcOpticalFlowPyrLK(first, second, points, None,
                                                 winSize=(31,31), maxLevel=4)
    back, valid2, _ = cv2.calcOpticalFlowPyrLK(second, first, tracked, None,
                                               winSize=(31,31), maxLevel=4)
    keep = (valid.ravel()==1) & (valid2.ravel()==1) & (np.linalg.norm((back-points)[:,0],axis=1) < 1.7)
    p, q = points[keep,0], tracked[keep,0]
    if len(p) < 16:
        raise ValueError("Insufficient matching scene features")
    # Tilting a wide-angle camera produces a projective image warp.
    m, inliers = cv2.findHomography(p, q, cv2.RANSAC, 3.5)
    count = int(inliers.sum()) if inliers is not None else 0
    if m is None or count < max(15, .48*len(p)):
        raise ValueError(f"Inconsistent image motion ({count}/{len(p)} scene features agree)")
    p = p[inliers.ravel().astype(bool)]
    if np.ptp(p[:,0]) < .28*w or np.ptp(p[:,1]) < .22*h:
        raise ValueError("Matches occupy too little of the image")
    center = np.array([w/2,h/2])
    projected = m @ np.array([*center,1.])
    return (projected[:2]/projected[2]-center), int(len(p))


def calibrate(board):
    board.ramp([0,0])
    CALIBRATION.unlink(missing_ok=True)
    columns, observations = [], []
    for axis in range(2):
        before = still()
        target = np.zeros(2)
        target[axis] = 5
        board.ramp(target)
        moved = still()
        board.ramp([0,0])
        returned = still()
        outward, n1 = displacement(before, moved)
        inward, n2 = displacement(moved, returned)
        size = (np.linalg.norm(outward)+np.linalg.norm(inward))*.5
        if size < 3 or np.linalg.norm(outward+inward) > 2.3+.42*size or np.dot(outward,inward) >= 0:
            raise ValueError(f"Unconfirmed axis {CHANNELS[axis]}, out {outward} back {inward}")
        columns.append((outward-inward)/10.)
        observations.append(dict(channel=CHANNELS[axis], out_px=outward.round(2).tolist(),
                                 back_px=inward.round(2).tolist(), features=[n1,n2]))
        print(json.dumps(observations[-1]), flush=True)
    matrix = np.column_stack(columns)
    if np.linalg.cond(matrix) > 4:
        raise RuntimeError("Image motion of the axes is insufficiently independent")
    record = dict(matrix=matrix.tolist(), observations=observations, stamp=time.monotonic())
    CALIBRATION.write_text(json.dumps(record))


def tracking_trial(board, seconds, log_path=LOG, live_calibration=None):
    continuous = seconds is None
    if continuous:
        jacobian = np.asarray(live_calibration["matrix"])
    else:
        calibration = json.loads(CALIBRATION.read_text())
        checked = calibration["stamp"]
        if not board.enabled[1]:
            checked = max(checked,board.last_pan_visual_check)
        if time.monotonic()-checked > 3600:
            raise ValueError("Repeat the direction check after repositioning the hardware")
        jacobian = np.asarray(calibration["matrix"])
    board.phase="TRACK"
    board.tracking_state="waiting"
    board.publish(True)
    if not continuous:
        board.ramp([board.pan_zero if board.has_pan_reference else 5,5])
        time.sleep(.4)
    if board.pan_zero and not continuous:
        # Give the participant time to enter the new forward view.
        deadline=time.monotonic()+40.
        while time.monotonic()<deadline:
            with urlopen("http://127.0.0.1:8766/status",timeout=2) as reply:
                first=json.load(reply)
            people=first.get("people",[])
            if first.get("fresh") and len(people)==1 and people[0]["score"] >= .45:
                break
            time.sleep(.2)
    controller = ImageCentering(jacobian, board.position)
    last_seq, count = None, 0
    start = time.monotonic()
    next_health = start
    handler = RotatingFileHandler(log_path, mode="a" if continuous else "w",
                                  maxBytes=2*1024*1024 if continuous else 0, backupCount=2)
    log = logging.Logger("waveshare.follow")
    log.addHandler(handler)
    with closing(handler):
        while continuous or time.monotonic()-start < seconds:
            try:
                with urlopen("http://127.0.0.1:8766/status",timeout=2) as reply:
                    state=json.load(reply)
            except (OSError,ValueError):
                if not continuous:
                    raise
                controller.reset_target()
                board.tracking_state="waiting"
                board.publish(True)
                time.sleep(.4)
                continue
            if state["sequence"] == last_seq:
                if continuous and not state.get("fresh"):
                    controller.reset_target()
                    board.tracking_state="waiting"
                    board.publish(True)
                time.sleep(.05)
                continue
            last_seq = state["sequence"]
            people=state.get("people", [])
            row=dict(t=round(time.monotonic()-start,2), seq=last_seq, candidates=len(people),
                     controller="settled_image",
                     before=board.position.round(2).tolist(), capture=state.get("capture"),
                     detector_frame=state["frames"], inference_ms=state.get("inference_ms"),
                     people=people,axis_enabled=board.enabled.tolist(),limits_deg=board.limits.tolist(),
                     pan_zero_deg=board.pan_zero)
            if time.monotonic() >= next_health:
                row["temp_c"] = int(Path("/sys/class/thermal/thermal_zone0/temp").read_text())/1000
                flags = subprocess.check_output(["vcgencmd","get_throttled"], text=True)
                row["throttle_flags"] = int(flags.strip().split("=")[-1], 16)
                if not board.enabled[1]:
                    row["tilt_pwm_off"]=bool(board.read(9)&0x10)
                    if not row["tilt_pwm_off"]:
                        raise RuntimeError("Expected tilt PWM to be disabled")
                clock = Path("/sys/devices/system/cpu/cpufreq/policy0/scaling_cur_freq")
                if clock.exists():
                    row["cpu_mhz"] = int(clock.read_text())/1000
                next_health = time.monotonic()+1
            valid_size = not continuous or [state.get("width"),state.get("height")]==live_calibration["size_px"]
            if not valid_size or len(people)!=1 or "error" in state or time.monotonic()-state.get("capture",0)>.95:
                row["state"]="waiting"
                controller.reset_target()
            else:
                person=people[0]
                x0,y0,x1,y1=person["box"]
                w,h=state["width"],state["height"]
                landmark = person.get("pitch_anchor_y")
                source = person.get("pitch_source","box")
                if controller.pitch_source != source:
                    controller.samples[1].clear()
                    controller.direction[1] = controller.pending_direction[1] = 0
                    controller.pitch_source = source
                anchor=np.array([(x0+x1)/2, landmark if landmark is not None else y0+.4*(y1-y0)])
                e=anchor-np.array([w/2,h/2])
                row.update(error_px=e.round(1).tolist(), score=round(person["score"],3),pitch_source=source)
                valid=board.enabled & np.array([not (x0<.02*w and x1>.98*w),
                                                landmark is not None or not (y0<.02*h and y1>.98*h)])
                row["usable_axes"] = valid.tolist()
                if person["score"]<.45 or not np.any(valid):
                    row["state"]="low_score_or_cropped"
                    controller.reset_target()
                else:
                    row["state"]=controller.update(board,row,e,valid,np.array([w,h]))
                    count+=int(row["state"]=="follow")
            row["after"]=board.position.round(2).tolist()
            row["pan_relative_deg"]=round(float(board.position[0]-board.pan_zero),2)
            row["decision_age_ms"] = round(1000*(time.monotonic()-row["capture"]),1) if row["capture"] else None
            log.info(json.dumps(row))
            board.tracking_state=row["state"]
            board.publish(True)
    print(json.dumps(dict(follow_commands=count, seconds=seconds, log=str(log_path))),flush=True)


def center_for_live(board, config, resume=False):
    """Enter the recorded envelope and home before handing control to tracking."""
    calibration = config["tracking_calibration"]
    matrix = np.asarray(calibration["matrix"],dtype=float)
    center = np.array([board.pan_zero,config["tilt_center_down_deg"]],dtype=float)
    if (matrix.shape!=(2,2) or not np.isfinite(matrix).all() or np.linalg.cond(matrix)>4
            or not board.enabled.all() or not np.array_equal(center,np.clip(center,0,board.limits))):
        raise ValueError("Invalid tracking calibration or center")
    with urlopen("http://127.0.0.1:8766/status",timeout=4) as reply:
        stream = json.load(reply)
    if not stream.get("fresh") or [stream.get("width"),stream.get("height")]!=calibration["size_px"]:
        raise RuntimeError("Live detector does not match the calibrated camera")

    parked = json.loads(VIEW_FILE.read_text()) if VIEW_FILE.exists() else {}
    # Older grid scans published the tilt in the phase label and kept both
    # channels' last low counter bytes when switching their outputs off.
    tilt = parked.get("tilt_down")
    phase = parked.get("phase","")
    if tilt is None and phase.startswith("GRID TILT "):
        tilt = float(phase.removeprefix("GRID TILT "))
    known_tilt = (not parked.get("active") and tilt is not None and board.read(9)&16
                  and board.read(8)==(board.ticks(tilt)&255))
    if known_tilt:
        board.position[1] = np.clip(tilt,0,board.limits[1])
    if (resume and known_tilt and phase=="TRACK" and parked.get("absolute")==board.position[0]
            and board.read(13)&16 and board.read(12)==(board.ticks(board.position[0])&255)
            and board.position[1]==tilt):
        board.phase="TRACK"
        board.enable()
        print(json.dumps(dict(resumed_deg=board.position.tolist())),flush=True)
        return
    board.phase="CENTER"
    board.enable()
    # On the reindexed mount the clearance reference for crossing is level.
    if abs(board.position[0]-center[0])>.1:
        crossing = center[1] if board.pitch_map else 0
        board.ramp([board.position[0],crossing])
        board.ramp([center[0],crossing])
    board.ramp(center)
    ready = time.monotonic()+.4
    time.sleep(.4)
    for _ in range(12):
        with urlopen("http://127.0.0.1:8765/frame.jpg",timeout=3) as reply:
            stamp=float(reply.headers["X-Capture-Monotonic"])
            frame=int(reply.headers["X-Frame-Id"])
            photo=reply.read()
        if stamp>=ready:
            break
        time.sleep(.08)
    else:
        raise RuntimeError("No fresh image of the center position")
    ticks=[]
    for channel,degree in zip(CHANNELS,center):
        lo,hi=board.read(8+4*channel),board.read(9+4*channel)
        value=lo+256*(hi&15)
        if hi&16 or value!=board.ticks(degree):
            raise RuntimeError("The servo center command did not match the controller readback")
        ticks.append(value)
    (DIRECTORY/"waveshare-follow-center.jpg").write_bytes(photo)
    record=dict(pan_relative_deg=float(center[0]-board.pan_zero),pan_absolute_deg=float(center[0]),
                tilt_down_deg=float(center[1]),pwm_ticks_pan_tilt=ticks,frame=frame,capture=stamp,
                limits=board.limits.tolist(),both_pwm_on=True)
    (DIRECTORY/"waveshare-follow-center.json").write_text(json.dumps(record))
    print(json.dumps(record),flush=True)


if __name__ == "__main__":
    def stop_motion(*_):
        raise KeyboardInterrupt("Motion stopped")
    signal.signal(signal.SIGTERM,stop_motion)
    signal.signal(signal.SIGINT,stop_motion)
    parser=argparse.ArgumentParser()
    parser.add_argument("action",choices=("calibrate","follow","follow-live"))
    parser.add_argument("--resume",action="store_true",help="Continue at the verified parked tracking pose")
    parser.add_argument("--seconds",type=int,default=32,choices=range(1,91),metavar="1..90")
    parser.add_argument("--log",type=Path,default=LOG)
    args=parser.parse_args()
    with (DIRECTORY/"waveshare-camera.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        config=json.loads(RANGE_FILE.read_text()) if RANGE_FILE.is_file() else {"limits":[10,10]}
        limits=config["limits"]
        if len(limits)!=2 or not (0 < limits[0] <= 180 and 0 <= limits[1] <= 180):
            raise ValueError(f"Invalid measured axis limits: {limits}")
        board=Waveshare(limits)
        try:
            if args.action=="calibrate" and not board.enabled.all():
                raise ValueError("Two-axis calibration requires two available axes")
            if args.action=="follow-live":
                center_for_live(board,config,resume=args.resume)
                tracking_trial(board,None,args.log,live_calibration=config["tracking_calibration"])
            else:
                board.enable()
                if args.action=="calibrate":
                    calibrate(board)
                else:
                    tracking_trial(board,args.seconds,args.log)
                park_pan = board.pan_zero if args.action=="follow" and board.has_pan_reference else 0.
                board.ramp([park_pan,0])
        finally:
            board.release()
