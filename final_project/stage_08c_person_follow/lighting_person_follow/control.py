"""Estimate target motion from stamped RGB-D points and regulate planar separation."""
from collections import deque
import math
import numpy as np
from .config import FOLLOW


class PersonTrack:
    def __init__(self):
        self.samples=deque(maxlen=9)
        self.position=None
        self.velocity=np.zeros(2)

    @property
    def stamp(self):
        return self.samples[-1][0] if self.samples else -1

    def observe(self,stamp,xyz):
        xyz=np.asarray(xyz,dtype=float)
        if xyz.shape!=(3,) or not np.isfinite(xyz).all() or stamp<=self.stamp:
            return False
        if self.samples and (stamp-self.stamp)/1e9>FOLLOW['stale_s']:
            self.samples.clear()
            self.position=None
            self.velocity.fill(0.)
        if self.samples:
            dt=(stamp-self.stamp)/1e9
            if np.linalg.norm(xyz-self.samples[-1][1])>.22+FOLLOW['max_person_speed_mps']*dt:
                return False
        self.samples.append((stamp,xyz.copy()))
        if len(self.samples)<3:
            return True
        points=np.array([point for _,point in self.samples])
        times=np.array([(t-stamp)/1e9 for t,_ in self.samples])
        if len(points)>=5:
            centered=times-times.mean()
            v=centered@points[:,:2]/max(centered@centered,1e-9)
            v*=min(1.,FOLLOW['max_person_speed_mps']/max(np.linalg.norm(v),1e-6))
            self.velocity=.65*v+.35*self.velocity
        # Transport the recent observations to their newest exposure before taking a median.
        recent=points[-3:].copy()
        recent[:,:2]-=times[-3:,None]*self.velocity
        self.position=np.median(recent,axis=0)
        return True

    def at(self,stamp):
        age=(stamp-self.stamp)/1e9
        if self.position is None or not -.05<=age<FOLLOW['stale_s']:
            return None
        p=self.position.copy()
        p[:2]+=np.clip(age,-.05,.25)*self.velocity
        return p


def drive(target_in_base,velocity_in_base,spacing):
    x,y=target_in_base[:2]
    distance=math.hypot(x,y)
    if distance<.01:
        return 0.,0.
    direction=np.array([x,y])/distance
    radial=float(direction@velocity_in_base)
    lateral=float(np.array([-direction[1],direction[0]])@velocity_in_base)
    bearing=math.atan2(y,x)
    angular=FOLLOW['bearing_gain']*bearing+lateral/distance
    linear=radial+FOLLOW['range_gain']*(distance-spacing)
    # Turn toward a subject at the side before asking the chassis to translate.
    linear*=max(0.,math.cos(bearing))
    return (float(np.clip(linear,-FOLLOW['max_reverse_mps'],FOLLOW['max_forward_mps'])),
            float(np.clip(angular,-FOLLOW['max_turn_rps'],FOLLOW['max_turn_rps'])))
