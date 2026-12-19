"""Measure remounted pitch using overlapping views and the horizontal pan axis."""
import argparse
import fcntl
import json
import math
from pathlib import Path
import signal
import time
from urllib.request import urlopen

import cv2
import numpy as np
from gimbal_trial import DIRECTORY, VIEW_FILE, Waveshare
from match_views import features, frame_pair


def capture(folder, number, pan, tilt):
    settled = time.monotonic() + .52
    time.sleep(.52)
    for _ in range(24):
        with urlopen("http://127.0.0.1:8765/frame.jpg", timeout=3) as rep:
            stamp = float(rep.headers["X-Capture-Monotonic"])
            seq = int(rep.headers["X-Frame-Id"])
            data = rep.read()
        if stamp >= settled:
            break
        time.sleep(.07)
    else:
        raise RuntimeError("Stale camera frame")
    name = f"{number:03d}_p{pan}_t{tilt}.jpg"
    (folder/name).write_bytes(data)
    gray = cv2.imdecode(np.frombuffer(data,np.uint8),0)
    mask = np.zeros_like(gray)
    mask[6:-6,6:-6] = 255
    with urlopen("http://127.0.0.1:8766/status",timeout=3) as rep:
        det = json.load(rep)
    if det.get("fresh") and abs(stamp-det["capture"]) < 1.2:
        for person in det.get("people",[]):
            x0,y0,x1,y1 = np.rint(person["box"]).astype(int)
            cv2.rectangle(mask,(x0-8,y0-8),(x1+8,y1+8),0,-1)
    return dict(pan=pan,tilt=tilt,frame=seq,file=name,t=stamp),(gray,mask,features([gray],[mask],max_features=1800)[0])


def tracked_background(first, second):
    a, ma, _ = first
    b, mb, _ = second
    corners = cv2.goodFeaturesToTrack(a, 950, .003, 5, mask=ma)
    if corners is None or len(corners) < 10:
        return None
    options = dict(winSize=(25,25), maxLevel=4)
    q, fwd, _ = cv2.calcOpticalFlowPyrLK(a,b,corners,None,**options)
    back, rev, _ = cv2.calcOpticalFlowPyrLK(b,a,q,None,**options)
    p,q = corners[:,0], q[:,0]
    ix,iy = np.rint(q).astype(int).T
    h,w = b.shape
    good = ((fwd[:,0] != 0) & (rev[:,0] != 0) & (np.linalg.norm(p-back[:,0],axis=1)<1.3)
            & (ix>=0) & (ix<w) & (iy>=0) & (iy<h) & (mb[iy.clip(0,h-1),ix.clip(0,w-1)] != 0))
    p,q = p[good],q[good]
    if len(p)<10:
        return None
    hom,keep=cv2.findHomography(p,q,cv2.RANSAC,2.5)
    if hom is None:
        return None
    selected=keep.ravel().astype(bool)
    p,q=p[selected],q[selected]
    if len(p)<10 or np.min(np.ptp(p,axis=0))<35:
        return None
    return p,q,np.median(q-p,axis=0)


def room_corners(gray):
    # The two upper corners show the curtain and window blinds in this setup.
    h,w=gray.shape
    mask=np.zeros_like(gray)
    mask[6:int(.15*h),6:int(.15*w)]=255
    mask[6:int(.15*h),int(.88*w):w-6]=255
    return mask


def rotation(p,q,f):
    def rays(pts):
        v=np.column_stack(((pts-[576,324])/f,np.ones(len(pts))))
        return v/np.linalg.norm(v,axis=1)[:,None]
    a,b=rays(p),rays(q)
    keep=np.ones(len(a),bool)
    for _ in range(4):
        u,_,v=np.linalg.svd(b[keep].T@a[keep])
        r=u@np.diag([1.,1.,np.linalg.det(u@v)])@v
        residual=np.linalg.norm(a@r.T-b,axis=1)*f
        keep=residual<=max(1.5,2.5*np.median(residual))
    vec=cv2.Rodrigues(r)[0].ravel()
    return np.degrees(vec),float(np.median(residual))


def main(args):
    folder=DIRECTORY/args.run
    folder.mkdir(exist_ok=False)
    with (DIRECTORY/"waveshare-camera.lock").open("a") as lock, (folder/"steps.jsonl").open("w",buffering=1) as log:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        b=Waveshare((180,180))
        try:
            prior=json.loads(VIEW_FILE.read_text()) if VIEW_FILE.exists() else {}
            b.limits[1]=180; b.enabled[1]=True
            b.position[:]=[prior.get("absolute",93.02),prior.get("tilt_down",0)]
            b.phase="CENTER";b.enable()
            prev=None; last=None; idx=0
            def take(pan,tilt):
                nonlocal prev,last,idx
                b.ramp([pan,tilt])
                for ch,angle in ((1,pan),(0,tilt)):
                    hi=b.read(9+4*ch)
                    if hi&16 or (hi&15)*256+b.read(8+4*ch)!=b.ticks(angle):
                        raise RuntimeError("PWM readback mismatch")
                rec,points=capture(folder,idx,pan,tilt);idx+=1
                if prev is not None:
                    pair=frame_pair(prev[2],points[2])
                    if pair is None or len(pair[0])<25:
                        alt=tracked_background(prev,points)
                        if alt is not None and (pair is None or len(alt[0])>len(pair[0])):
                            pair=alt
                            rec["method"]="background_flow"
                    if args.room and (pair is None or len(pair[0])<10):
                        left,right=prev[0],points[0]
                        m,n=room_corners(left),room_corners(right)
                        a,c=features([left,right],[m,n],max_features=650)
                        alt=frame_pair(a,c)
                        if alt is None or len(alt[0])<10:
                            alt=tracked_background((left,m,a),(right,n,c))
                        if alt is not None and np.ptp(alt[0][:,0])>left.shape[1]*.6:
                            pair=alt
                            rec["method"]="curtain_and_blinds"
                    if args.table and (pair is None or len(pair[0])<10):
                        a,bg=prev[0],points[0]
                        m=np.zeros_like(a)
                        m[int(.84*a.shape[0]):-5,8:-8]=255
                        pts=features([a,bg],[m,m],max_features=1200)
                        alt=frame_pair(*pts)
                        if alt is None or len(alt[0])<10:
                            alt=tracked_background((a,m,None),(bg,m,None))
                        if alt is not None and np.ptp(alt[0][:,0])>120:
                            pair=alt
                            rec["method"]="tabletop"
                    rec["ok"]=False
                    if pair is not None:
                        p,q,shift=pair
                        span=np.ptp(p,axis=0)
                        vectors=[rotation(p,q,f) for f in (435,470,510)]
                        vec,fit=vectors[1]
                        dp,dt=pan-last["pan"],tilt-last["tilt"]
                        component=vec[0] if dt else vec[1]
                        direction=np.sign(dt or dp)
                        dist=np.linalg.norm(q-p,axis=1)
                        rec.update(inliers=len(p),shift=shift.round(2).tolist(),rotation=vec.round(3).tolist(),fit_px=round(fit,2))
                        if dp:
                            rec["pitch_from_pan"]=[round(math.degrees(math.atan2(v[2]*np.sign(v[1]),math.hypot(v[0],v[1]))),2) for v,_ in vectors]
                        rec["ok"]=bool(len(p)>=10 and np.min(span)>35 and np.median(dist)>3 and (component*direction>.28 if dt else np.linalg.norm(vec)>.6 and component*direction>0))
                log.write(json.dumps(rec)+"\n")
                print(json.dumps(rec),flush=True)
                if rec.get("ok") is False: raise RuntimeError("Image did not confirm step")
                prev,last=points,rec
                return rec
            start=int(round(b.position[1]))
            bearing=args.bearing
            take(bearing,start)
            for tilt in range(start,args.end+1,5):
                if tilt!=start: take(bearing,tilt)
                if args.tilt_only:
                    continue
                if tilt==start or tilt==args.end or tilt%args.interval==0:
                    block=[take(bearing+offset,tilt) for offset in (5,10,5,0)]
                    angles=[r["pitch_from_pan"][1] for r in block]
                    if np.median(angles)>=args.stop_down:
                        break
        finally: b.release()

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("run")
    parser.add_argument("end",type=int)
    parser.add_argument("--stop-down",type=float,default=30)
    parser.add_argument("--interval",type=int,default=20)
    parser.add_argument("--bearing",type=int,default=90,choices=range(171))
    parser.add_argument("--tilt-only",action="store_true")
    parser.add_argument("--room",action="store_true")
    parser.add_argument("--table",action="store_true")
    cv2.setNumThreads(2)
    signal.signal(signal.SIGTERM,lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    main(parser.parse_args())

