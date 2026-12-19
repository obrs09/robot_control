"""Walk each Waveshare axis through its range and check the real camera movement."""
import argparse
import fcntl
import json
import signal
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np

from gimbal_trial import CALIBRATION, DIRECTORY, RANGE_FILE, Waveshare, displacement, still


class OperatorStop(Exception):
    pass


def stop_now(*_):
    raise OperatorStop("Range check interrupted")


def small_frame():
    image = still()
    return cv2.resize(image, (image.shape[1]//2, image.shape[0]//2), interpolation=cv2.INTER_AREA)


def image_check(before, after, axis, step, sensitivity):
    try:
        shift, count = displacement(before,after)
    except (ValueError, cv2.error) as error:
        return dict(check="insufficient_features",reason=str(error))
    # Convert back to the 1152 x 648 preview coordinates.
    shift = 2*shift
    expected = sensitivity[:,axis]
    projected = float(np.dot(shift,expected)/np.linalg.norm(expected))
    threshold = max(2.5, .15*step*np.linalg.norm(expected))
    if projected >= threshold:
        check = "moving"
    elif np.linalg.norm(shift) < threshold:
        check = "no_visible_travel"
    else:
        check = "inconsistent_direction"
    return dict(check=check, shift_px=shift.round(1).tolist(), features=count)


def check_range(board, path):
    board.ramp([0,0])
    matrix = np.array(json.loads(CALIBRATION.read_text())["matrix"])
    tested, pan_scales = [], []
    with path.open("x", buffering=1) as log:
        for axis, name in enumerate(("pan","tilt")):
            end = int(board.limits[axis])
            if not board.enabled[axis]:
                tested.append(0)
                continue
            interval = 10 if axis == 0 else 5
            targets = sorted(set(range(interval,end,interval)) | {max(1,end-5),end})
            before, previous, last_moving = small_frame(), 0, 0
            for angle in targets:
                target = np.zeros(2)
                target[axis] = angle
                board.ramp(target)
                after = small_frame()
                observed = image_check(before,after,axis,angle-previous,matrix)
                if observed["check"] in ("no_visible_travel","inconsistent_direction"):
                    after = small_frame()
                    observed = image_check(before,after,axis,angle-previous,matrix)
                flags = int(subprocess.check_output(["vcgencmd","get_throttled"],text=True).strip().split("=")[1],16)
                row = dict(axis=name, angle_deg=angle, previous_deg=previous, flags=hex(flags), **observed)
                log.write(json.dumps(row)+"\n")
                print(json.dumps(row),flush=True)
                if flags&1:
                    raise OperatorStop("Current undervoltage during sweep")
                if observed["check"] in ("no_visible_travel","inconsistent_direction"):
                    break
                if observed["check"] == "moving":
                    if axis==0:
                        pan_scales.append(observed["shift_px"][0]/(angle-previous))
                    last_moving = angle
                before, previous = after, angle
            tested.append(last_moving)
            board.ramp([0,0])
            time.sleep(.3)
    if any(angle<5 for angle,enabled in zip(tested,board.enabled) if enabled):
        raise RuntimeError(f"Insufficient visual confirmation: {tested}")
    record=json.loads(RANGE_FILE.read_text()) if RANGE_FILE.exists() else {}
    record.update(limits=tested, requested=board.limits.tolist(), log=path.name,
                  basis="command angles with verified camera image motion")
    if len(pan_scales)>=4:
        record["pan_image_px_per_degree"]=float(np.median(pan_scales))
    temp=RANGE_FILE.with_suffix(".tmp")
    temp.write_text(json.dumps(record))
    temp.replace(RANGE_FILE)
    print(json.dumps(record),flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--pan",required=True,type=int,choices=range(5,181),metavar="5..180")
    parser.add_argument("--tilt",required=True,type=int,choices=range(5,91),metavar="5..90")
    parser.add_argument("--log",type=Path,required=True)
    args=parser.parse_args()
    cv2.setNumThreads(1)
    signal.signal(signal.SIGTERM,stop_now)
    signal.signal(signal.SIGINT,stop_now)
    with (DIRECTORY/"waveshare-camera.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        board=Waveshare((args.pan,args.tilt))
        try:
            board.enable()
            try:
                check_range(board,args.log)
            except OperatorStop:
                raise
            except Exception:
                board.ramp([0,0])
                raise
        finally:
            board.release()
