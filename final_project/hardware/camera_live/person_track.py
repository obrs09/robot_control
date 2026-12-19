"""Single-subject image-space association. Predictions never count as detections."""
import math
import time

import numpy as np


def iou(a,b):
    w = max(0,min(a[2],b[2])-max(a[0],b[0]))
    h = max(0,min(a[3],b[3])-max(a[1],b[1]))
    area = sum((box[2]-box[0])*(box[3]-box[1]) for box in (a,b))
    return w*h/(area-w*h)


def center(box):
    return (box[:2]+box[2:])/2


class SubjectTrack:
    """One constant-velocity Kalman state for both image axes, in pixels."""
    def __init__(self):
        self.id = str(time.monotonic_ns())
        self.stamp = self.box = None
        self.state = "searching"

    def select(self, people, percent, stamp):
        if self.state in ("ambiguous","lost"):
            return None
        candidates = [(p,np.asarray(p["box"],float)) for p in people
                      if percent/100 <= p["score"] <= 1]
        candidates = [(p,b) for p,b in candidates if b.shape==(4,) and np.all(np.isfinite(b))
                      and np.all(b[2:]>b[:2])]
        if self.stamp is None:
            if not candidates:
                return None
            p,box = max(candidates,key=lambda pair:pair[0]["score"])
            if any(q is not p and (q["score"]==p["score"] or iou(box,b)>.45) for q,b in candidates):
                self.state = "ambiguous"
                return None
            self.x = np.array([center(box),[0.,0.]])
            self.P = np.diag([.04**2,.6**2])*(box[3]-box[1])**2
        else:
            dt = stamp-self.stamp
            if not 0 < dt <= 1.5:
                self.state = "lost"
                return None
            h = self.box[3]-self.box[1]
            F = np.array([[1.,dt],[0.,1.]])
            x = F @ self.x
            g = np.array([dt*dt/2,dt])
            P = F @ self.P @ F.T + np.outer(g,g)*(.8*h)**2
            predicted = self.box+np.tile(x[0]-center(self.box),2)
            ranked = []
            for p,box in candidates:
                ratio = (box[3]-box[1])/h
                offset = np.linalg.norm(center(box)-x[0])/h
                shared = iou(predicted,box)
                if not .72<=ratio<=1.35 or offset>.34 or (shared<.08 and offset>.18):
                    continue
                cost = .45*(1-shared)+.35*offset+.15*abs(math.log(ratio))+.05*(1-p["score"])
                ranked.append((cost,p,box))
            ranked.sort(key=lambda item:item[0])
            if not ranked:
                self.state = "missing"
                return None
            _,p,box = ranked[0]
            if len(ranked)>1 and (ranked[1][0]-ranked[0][0]<.10 or iou(box,ranked[1][2])>.45):
                self.state = "ambiguous"
                return None
            K = P[:,0]/(P[0,0]+(.035*h)**2)
            self.x = x+np.outer(K,center(box)-x[0])
            self.P = P-np.outer(K,P[0])
        self.box,self.stamp,self.state = box,stamp,"tracking"
        return p
