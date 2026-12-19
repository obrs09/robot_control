"""Capture-time landmark corrections using the Lab 5 odometry history."""
from collections import deque
import math
import numpy as np
from .lab5_math import (planar, planar_inverse, xytheta, normalize_angle, matrix_from_pose, world_robot_from_tag)


class OdomHistory:
    def __init__(self):
        self.samples = deque()
        self.origin = None

    def add(self, stamp, x, y, yaw):
        if self.samples and stamp <= self.samples[-1][0]:
            return
        pose = planar(x, y, yaw)
        if self.origin is None:
            self.origin = planar_inverse(pose)
        self.samples.append((stamp, self.origin @ pose))
        while len(self.samples) > 2 and self.samples[1][0] < stamp - 2_000_000_000:
            self.samples.popleft()

    def at(self, stamp):
        if not self.samples or not self.samples[0][0] <= stamp <= self.samples[-1][0]:
            return None
        prev_t, prev = self.samples[0]
        for t, pose in self.samples:
            if t == stamp:
                return pose
            if t > stamp:
                if t - prev_t > 500_000_000:
                    return None
                fraction = (stamp - prev_t) / (t - prev_t)
                x, y, a = xytheta(prev)
                x1, y1, b = xytheta(pose)
                return planar(x + fraction*(x1-x), y + fraction*(y1-y),
                              a + fraction*normalize_angle(b-a))
            prev_t, prev = t, pose
        return None


class MapOdom:
    def __init__(self,course):
        cfg=course.mobile
        self.history=OdomHistory()
        self.alignment=planar(*course.start)
        self.camera=matrix_from_pose(cfg['base_from_camera'])
        self.tags={str(k):matrix_from_pose(v) for k,v in cfg['tag_world_poses'].items()}
        self.pending=deque(maxlen=48)
        self.last_correction=-1
        self.accepted_stamps = {}

    def observe(self,stamp,tag,camera_tag):
        if tag in self.tags and stamp >= self.last_correction and stamp > self.accepted_stamps.get(tag,-1):
            self.pending.append((stamp,tag,camera_tag))

    def tag_stamps_seconds(self):
        return {tag: stamp*1e-9 for tag,stamp in self.accepted_stamps.items()}

    def update(self,stamp,x,y,yaw):
        self.history.add(stamp,x,y,yaw)
        future=[]
        for t,tag,obs in sorted(self.pending,key=lambda item:item[0]):
            if t>stamp:
                future.append((t,tag,obs))
                continue
            rel=self.history.at(t)
            if t<self.last_correction or t<=self.accepted_stamps.get(tag,-1) or rel is None or stamp-t>500_000_000:
                continue
            world=world_robot_from_tag(self.tags[tag],obs,self.camera)
            fixed=planar(world[0,3],world[1,3],math.atan2(world[1,0],world[0,0]))
            dx,dy,da=xytheta(planar_inverse(self.alignment@rel)@fixed)
            if math.hypot(dx,dy)<=.4 and abs(da)<=.45:
                if t > self.last_correction:
                    self.alignment=fixed@planar_inverse(rel)
                    self.last_correction=t
                self.accepted_stamps[tag]=t
        self.pending=deque(future,maxlen=48)
        return np.array(xytheta(self.alignment@self.history.samples[-1][1]))


