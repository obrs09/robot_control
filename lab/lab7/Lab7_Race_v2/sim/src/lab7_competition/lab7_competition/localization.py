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
        self.initial_alignment=self.alignment.copy()
        self.straight=bool(cfg.get('straight_test'))
        self.filter_fixes=self.straight or bool(cfg.get('corner_cut_m', 0.))
        self.windows={}
        self.last_visual=None
        self.last_applied=None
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

    def consensus(self, tag, stamp, transform):
        """Compare distinct captures in the same odometry frame, even while moving."""
        window = self.windows.setdefault(tag, deque(maxlen=3))
        if window and stamp <= window[-1][0]:
            return None
        if window and stamp - window[-1][0] > 500_000_000:
            window.clear()
        raw = self.history.samples[-1][1]
        current = transform @ raw
        for _, old in window:
            dx, dy, da = xytheta(planar_inverse(current) @ old @ raw)
            if math.hypot(dx,dy) > .025 or abs(da) > .04:
                window.clear()
                break
        window.append((stamp, transform))
        if len(window) < 3:
            return None
        # Median in local coordinates avoids both motion lag and yaw wraparound.
        delta = [xytheta(planar_inverse(current) @ prior @ raw) for _,prior in window]
        return current @ planar(*np.median(delta, axis=0)) @ planar_inverse(raw)

    def diagnostics(self):
        data = {'tag_seen': self.last_visual, 'tag_used': self.last_applied}
        if self.history.samples:
            stamp, raw = self.history.samples[-1]
            data['odom_xy'] = (self.initial_alignment @ raw)[:2,2].round(3).tolist()
            if self.last_correction >= 0:
                data['fix_age_s'] = round((stamp-self.last_correction)*1.e-9, 2)
        return data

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
            max_shift,max_yaw=(.08,math.radians(8)) if self.straight else (.4,.45)
            if not (math.hypot(dx,dy)<=max_shift and abs(da)<=max_yaw):
                self.last_visual = [tag, 'outlier']
                self.windows.pop(tag, None)
                continue
            candidate = fixed @ planar_inverse(rel)
            if self.filter_fixes:
                candidate = self.consensus(tag, t, candidate)
                if candidate is None:
                    self.last_visual = [tag, 'pending']
                    continue
            self.last_visual = [tag, 'confirmed']
            if t > self.last_correction:
                self.alignment=candidate
                self.last_correction=t
                self.last_applied=[tag, *(candidate @ rel)[:2,2].round(3).tolist()]
            self.accepted_stamps[tag]=t
        self.pending=deque(future,maxlen=48)
        return np.array(xytheta(self.alignment@self.history.samples[-1][1]))


