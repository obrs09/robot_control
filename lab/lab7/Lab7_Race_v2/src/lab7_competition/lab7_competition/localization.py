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
        self.tag_checks = {}
        self.tag_frames = {}
        self.processed = {}
        self.checkpoint = None
        self.window_modes = {}
        self.clear_reference()

    def clear_reference(self):
        self.reference=None
        self.relative_tag=None
        self.reference_window=deque(maxlen=3)
        self.tracking_window=deque(maxlen=3)

    def relative_fix(self,tag,t,obs,rel,check):
        """Use changes in a fixed tag's range and bearing over one straight.

        A stationary observation constrains a local scale and angular offset.
        It cannot establish absolute position or a new camera calibration.
        Only subsequent motion supplies a correction, at image capture time.
        """
        pred=self.alignment@rel
        expected=pred[:2,:2].T@(self.tags[tag][:2,3]-pred[:2,2])-self.camera[:2,3]
        ray=self.camera[:3,:3]@obs[:3,3]
        distance=math.hypot(*expected)
        measured=math.hypot(*ray[:2])
        if obs[2,3]<=0 or min(distance,measured)<.50 or expected[0]<=0 or ray[0]<=0:
            return False
        bearing=normalize_angle(math.atan2(ray[1],ray[0])-math.atan2(expected[1],expected[0]))
        scale=distance/measured
        if not (.72<=scale<=1.30 and abs(bearing)<=math.radians(12)
                and abs(ray[2]*scale+self.camera[2,3]-self.tags[tag][2,3])<=.08+.06*distance):
            return False
        if self.checkpoint is not None:
            window=self.reference_window
            if window and t<=window[-1][0]:
                return False
            if window and (t-window[-1][0]>500_000_000 or any(
                    abs(bearing-b)>.014 or abs(scale-s)>.025 for _,s,b in window)):
                window.clear()
            window.append((t,scale,bearing))
            check.update(result='pending_relative',samples=len(window))
            if len(window)==3:
                scale0,bias=np.median([item[1:] for item in window],axis=0)
                self.reference=(tag,t,float(scale0),float(bias),pred[:2,0].copy(),self.alignment.copy())
                self.relative_tag=dict(tag=tag,stamp=t*1.e-9,tracking=False,
                                       scale=round(float(scale0),4),bias_deg=round(math.degrees(bias),2))
                check.update(result='relative_reference',method='range_bearing')
            self.last_visual=[tag,check['result']]
            return True
        _,start,scale0,bias,axis,baseline=self.reference
        window=self.tracking_window
        if t<=start or (window and t<=window[-1][0]):
            return False
        # Compare against the uncorrected checkpoint frame to avoid accumulating
        # the same range residual on every image.
        original=baseline@rel
        if original[:2,0]@axis<math.cos(.32):
            return False
        angular=normalize_angle(bearing-bias)
        offset=distance-measured*scale0+float((pred[:2,2]-original[:2,2])@axis)
        if abs(angular)>.09 or abs(offset)>.10:
            window.clear()
            return False
        if window and (t-window[-1][0]>500_000_000 or any(
                abs(offset-d)>.040 or abs(angular-a)>.035 for _,d,a in window)):
            window.clear()
        window.append((t,offset,angular))
        check.update(result='pending_tracking',samples=len(window))
        if len(window)==3:
            shift,angle=np.median([item[1:] for item in window],axis=0)
            previous=float((self.alignment[:2,2]-baseline[:2,2])@axis)
            shift=float(np.clip(shift,-.02,.02))
            change=float(np.clip(shift-previous,-.004,.004))
            self.alignment[:2,2]+=change*axis
            self.relative_tag=dict(tag=tag,stamp=t*1.e-9,tracking=True,
                                   bearing_rad=round(float(angle),5),along_m=round(previous+change,4))
            check.update(result='relative_tracking',method='range_bearing')
            self.last_visual=[tag,check['result']]
        return True

    def finish_wall_track(self,event):
        """Carry a supported straight-line estimate into the next turn once,
        at rest. Never change raw wheel history or the measured step length."""
        if not (self.straight and event.get('event')=='route_step_done'
                and event.get('command')=='forward_m' and event.get('wall_windows',0)>=5):
            return False
        before=np.asarray(event['pre_wall_pose'],dtype=float)
        after=np.asarray(event['pose'],dtype=float)
        if (not np.isfinite([before,after]).all() or np.linalg.norm(after[:2]-before[:2])>.100001
                or abs(normalize_angle(after[2]-before[2]))>.100001):
            return False
        self.alignment=planar(*after)@planar_inverse(planar(*before))@self.alignment
        self.clear_reference()
        self.windows.clear()
        self.pending.clear()
        return True

    def set_checkpoint(self, tag, after_ns=0):
        self.checkpoint = (str(tag),after_ns) if tag is not None else None
        if tag is not None:
            self.clear_reference()
            self.windows.pop(str(tag),None)

    def observe(self,stamp,tag,camera_tag):
        if tag in self.tags:
            self.tag_frames[tag] = self.tag_frames.get(tag,0)+1
            self.tag_checks.setdefault(tag,dict(result='waiting_for_odometry', stamp=stamp))
        if tag in self.tags and stamp >= self.last_correction and stamp > self.accepted_stamps.get(tag,-1):
            self.pending.append((stamp,tag,camera_tag))
        elif tag in self.tags:
            self.tag_checks[tag]['result'] = 'old_or_duplicate'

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
        if self.relative_tag:
            data['relative_tag']=self.relative_tag
        if self.history.samples:
            stamp, raw = self.history.samples[-1]
            data['odom_xy'] = (self.initial_alignment @ raw)[:2,2].round(3).tolist()
            if self.last_correction >= 0:
                data['fix_age_s'] = round((stamp-self.last_correction)*1.e-9, 2)
        return data

    def update(self,stamp,x,y,yaw,stationary=False):
        self.history.add(stamp,x,y,yaw)
        future=[]
        for t,tag,obs in sorted(self.pending,key=lambda item:item[0]):
            if t>stamp:
                future.append((t,tag,obs))
                continue
            if t<=self.processed.get(tag,-1):
                continue
            self.processed[tag]=t
            rel=self.history.at(t)
            if t<self.last_correction or t<=self.accepted_stamps.get(tag,-1) or rel is None or stamp-t>500_000_000:
                self.tag_checks[tag] = dict(result='stale_or_unmatched_odometry',stamp=t)
                continue
            if not np.isfinite(obs).all():
                self.tag_checks[tag]=dict(result='invalid_transform',stamp=t)
                continue
            if self.straight and self.checkpoint is not None:
                wanted,after=self.checkpoint
                if tag!=wanted or t<=after or not stationary:
                    self.tag_checks[tag]=dict(result='other_id' if tag!=wanted else 'before_stop',stamp=t)
                    continue
                if obs[2,3]<=0:
                    self.tag_checks[tag]=dict(result='invalid_depth',stamp=t)
                    continue
            if self.straight and self.checkpoint is None and self.reference is not None:
                if tag==self.reference[0]:
                    check=self.tag_checks[tag]=dict(stamp=t,result='relative_outlier')
                    self.relative_fix(tag,t,obs,rel,check)
                    continue
            world=world_robot_from_tag(self.tags[tag],obs,self.camera)
            fixed=planar(world[0,3],world[1,3],math.atan2(world[1,0],world[0,0]))
            dx,dy,da=xytheta(planar_inverse(self.alignment@rel)@fixed)
            check = self.tag_checks[tag] = dict(stamp=t, shift_m=round(math.hypot(dx,dy),3),
                                                 yaw_deg=round(math.degrees(da),1),
                                                 camera_xyz=obs[:3,3].round(4).tolist(),method='full_pose')
            max_shift,max_yaw=(.08,math.radians(8)) if self.straight else (.4,.45)
            valid = math.hypot(dx,dy)<=max_shift and abs(da)<=max_yaw
            if self.straight and self.checkpoint is not None:
                # A distant or foreshortened square's fitted rotation can move the
                # inferred base by tens of cm. Its centre is independent of print roll.
                # Keep wheel heading and lateral lane tracking, correct range only.
                pred=self.alignment@rel
                centre=(self.camera@obs)[:3,3]
                delta=pred[:2,:2].T@(self.tags[tag][:2,3]-pred[:2,2])-centre[:2]
                dz=float(self.tags[tag][2,3]-centre[2])
                check.update(centre_error_m=delta.round(4).tolist(),height_error_m=round(dz,4))
                if np.linalg.norm(delta)<=max_shift and abs(dz)<=.08:
                    fixed=pred@planar(float(delta[0]),0.,0.)
                    valid=True
                    check['method']='centre_range_wheel_heading'
            if not valid:
                if self.straight and self.checkpoint is not None and self.relative_fix(tag,t,obs,rel,check):
                    self.windows.pop(tag,None)
                    continue
                self.last_visual = [tag, 'outlier']
                check['result'] = 'outlier'
                self.windows.pop(tag, None)
                continue
            candidate = fixed @ planar_inverse(rel)
            if self.filter_fixes:
                if self.window_modes.get(tag)!=check['method']:
                    self.windows.pop(tag,None)
                    self.window_modes[tag]=check['method']
                candidate = self.consensus(tag, t, candidate)
                if candidate is None:
                    self.last_visual = [tag, 'pending']
                    check.update(result='pending_consensus', samples=len(self.windows[tag]))
                    continue
            self.last_visual = [tag, 'confirmed']
            check['result'] = 'confirmed'
            if self.reference is not None:
                self.clear_reference()
            if t > self.last_correction:
                self.alignment=candidate
                self.last_correction=t
                self.last_applied=[tag, *(candidate @ rel)[:2,2].round(3).tolist()]
            self.accepted_stamps[tag]=t
        self.pending=deque(future,maxlen=48)
        return np.array(xytheta(self.alignment@self.history.samples[-1][1]))


