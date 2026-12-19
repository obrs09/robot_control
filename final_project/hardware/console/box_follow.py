"""Runtime distance follow using detector boxes only. No pose model or ground ray."""
import math
from collections import deque
from dataclasses import dataclass
from statistics import median

from lamp_sync import finite
from person_follow import CALIBRATION_TIMEOUT, FollowSession
from person_view import (CACHED_FRAME_AGE, FRAME_AGE, Sight, WaitingExposure,
                         add_sample, camera_ray, exposure_pose, overlap, selected_person, rotate)


class MissingBox(WaitingExposure):
    """A fresh, correctly sized exposure with no accepted detection."""


REACQUIRE_GAP = 1.5  # seconds between the last good exposure and first candidate


class RangeFilter:
    """Radial constant-velocity Kalman filter. Distances in m at exposure time."""
    def __init__(self):
        self.points = deque(maxlen=3)
        self.value = self.raw = self.stamp = self.rate = None
        self.velocity = 0.  # Subject velocity, excluding motion of the axle.
        self.quality = None

    def update(self, stamp, raw, axle, point, aspect_ratio):
        # Reproject previous raw points onto the new axle before comparing
        # heights. A stationary person should not appear to walk as we drive.
        if not .72 <= aspect_ratio <= 1.40:
            raise ValueError("人体框宽高比明显改变，请站直并检查遮挡")
        noisy = not .84 <= aspect_ratio <= 1.19
        variance = (max(.025,raw*.018)*(2.5 if noisy else 1.))**2
        self.quality = "reduced" if noisy else "normal"
        if self.stamp is None:
            self.value = raw
            self.p,self.c,self.v = variance,0.,.35**2
        else:
            dt = stamp-self.stamp
            if not 0 < dt <= FRAME_AGE:
                raise ValueError("测距曝光不连续")
            previous = math.dist(self.points[-1],axle)
            travel = self.raw-previous
            predicted = self.value-travel+self.velocity*dt
            z = raw
            if len(self.points)>=2:
                older = math.dist(self.points[-2],axle)
                # Preserve sustained motion, suppress isolated box-height spikes.
                if (raw-previous)*(previous-older)<=0:
                    z = median((older,previous,raw))
            elif abs(raw-previous)>.12:
                self.quality = "reduced"
                variance *= 9
            # F=[[1,dt],[0,1]], H=[1,0]. Acceleration noise in m/s².
            q = .85**2
            p = self.p+2*dt*self.c+dt*dt*self.v+q*dt**4/4
            c = self.c+dt*self.v+q*dt**3/2
            v = self.v+q*dt**2
            k0,k1 = p/(p+variance),c/(p+variance)
            self.value = predicted+k0*(z-predicted)
            self.velocity = max(-1.2,min(1.2,self.velocity+k1*(z-predicted)))
            self.p,self.c,self.v = (1-k0)*p,(1-k0)*c,v-k1*c
            self.rate = self.velocity-travel/dt
        self.points.append(point)
        self.raw,self.stamp = raw,stamp
        return self.value


@dataclass(frozen=True)
class BoxSample:
    capture: float
    box: tuple
    height: float
    aspect: float
    sight: Sight | None
    pose_reason: str


class BoxFollow(FollowSession):
    def __init__(self):
        super().__init__()
        self.scale = self.aspect = None
        self.recovery = None
        self.problem = "等待人体框"
        self.ranging = RangeFilter()
        self.ramp = None

    def invalidate(self, reason):
        if self.pending or self.scale is not None:
            self.note = reason + "，请重新标定"
        self.pending = self.scale = self.aspect = self.reference_m = None
        self.recovery = self.missed_frame = None
        self.lock_id = self.point = self.aim = self.estimate = self.bearing = None
        self.sights.clear()
        self.problem = reason
        self.ranging = RangeFilter()
        self.ramp = None

    def release(self):
        if self.pending:
            self.invalidate("已取消标定")
        super().release()
        self.ramp = None

    def filtered(self):
        # Cached frames get only the measured change in axle pose. Never
        # integrate a predicted velocity across a gap in detections.
        if self.estimate is None or self.ranging.raw is None:
            return self.estimate
        return self.estimate + (self.ranging.value-self.ranging.raw)

    def motion(self):
        if self.lock_id is None or self.problem or self.awaiting_frame(self.updated):
            return (0,0), "仅静止预览" if self.estimate is not None else "等待测距"
        if self.stationary or self.estimate is None:
            return (0,0), "等待测距"
        error = min(self.estimate,self.filtered())-self.goal
        rate = self.ranging.rate or 0.
        prediction = max(-.09,min(.09,.30*rate))
        if self.ranging.quality=="reduced":
            return (0,0), "人体框变化较大，等待稳定"
        if not self.closing and len(self.ranging.points)>=2:
            if math.dist(self.ranging.points[-2],self.pose[:2]) <= self.goal+.07:
                return (0,0), "人靠近，原地等待" if error<-.15 else "保持间距"
        return self._regulate(error,prediction)

    def drive_motion(self, now):
        target,_ = self.motion()
        if target==(0,0) or self.awaiting_frame(now):
            self.ramp = None
            return (0,0)
        stamp,old = self.ramp or (now-.04,(0,0))
        dt = max(0.,min(.10,now-stamp))
        # Increase speed gradually, brake faster. Never coast through a stop,
        # a sign reversal, or a request to switch to an in-place turn.
        def ramp(a,b):
            if not b or a*b<0:
                return 0.
            limit = (260 if abs(b)>abs(a) else 500)*dt
            return a+max(-limit,min(limit,b-a))
        wheels = tuple(ramp(a,b) for a,b in zip(old,target))
        if sum(target)==0:
            speed = min(map(abs,wheels))
            wheels = tuple(math.copysign(speed,w) for w in target)
        self.ramp = now,wheels
        return tuple(round(w) for w in wheels)

    def request_calibration(self, reference, goal, seq, base, now):
        if self.pending or self.scale is not None or self.run_id is not None:
            raise ValueError("请先取消上次标定")
        self.check_reference(reference)
        self.check_stopped(base)
        self.set_goal(goal)
        self.pending = (now+CALIBRATION_TIMEOUT, seq)
        self.reference_m = float(reference)
        self.note = ""
        if self.sights and not self.awaiting_frame(now):
            self._calibrate()

    def _calibrate(self):
        # One box gives a provisional reference. Require independent confirmation
        # of the subject and scale before issuing a drive-capable lock.
        latest = self.sights[-1]
        self.estimate = self.reference_m
        if len(self.sights)<2:
            self.problem = "已取到人体框，正在确认站位"
            return
        prev = self.sights[-2]
        if (latest.capture-prev.capture > FRAME_AGE or overlap(prev.box,latest.box)<.55 or
                abs(latest.height/prev.height-1) > .08):
            self.problem = "人体框变化较大，请站稳片刻"
            return
        if latest.sight is None and not self.stationary and not latest.pose_reason:
            self.problem = "已取得人体框，等待曝光时刻的云台和底盘角度"
            return
        stable = [s for s in self.sights if latest.capture-s.capture<=1.5
                  and overlap(s.box,latest.box)>=.55 and abs(s.height/latest.height-1)<=.08]
        self.scale = self.reference_m * median(s.height for s in stable)
        self.aspect = median(s.aspect for s in stable)
        if latest.sight is not None and not self.stationary:
            self.lock_id = self.pending[1]
        self.pending = None
        self._locate(latest)

    def _locate(self, sample):
        # Apparent height is inversely proportional to range for a standing
        # subject. Width is only a posture/occlusion check, never a range input.
        distance = self.scale/sample.height
        if not .55 <= distance <= 6. or not .60 <= sample.aspect/self.aspect <= 1.55:
            raise ValueError("人体框比例变化过大，请核对站姿和遮挡")
        if self.lock_id is None:
            self.estimate = distance
            self.problem = sample.pose_reason or "仅静止预览，底盘恢复后请重新标定"
            return
        if sample.sight is None:
            raise ValueError(sample.pose_reason or "曝光与姿态时间不匹配")
        aim = sample.sight.at_radius(distance)
        point = aim[:2]
        if self.point is not None:
            dt = sample.capture-self.point_stamp
            if dt > FRAME_AGE or math.dist(point,self.point) > .16+1.2*dt:
                raise ValueError("人体位置跳变或观测不连续")
        filtered = self.ranging.update(sample.capture,distance,sample.sight.axle,point,sample.aspect/self.aspect)
        self.point, self.point_stamp = point,sample.capture
        self.aim = sample.sight.at_radius(filtered)
        x,y,yaw = self.pose
        bx,by = rotate(point[0]-x,point[1]-y,-yaw)
        self.estimate, self.bearing = math.hypot(bx,by), math.atan2(by,bx)
        self.problem = ""

    def _miss(self, obs, reason):
        self.ranging = RangeFilter()
        self.ramp = None
        # Revoke the old lock immediately. Keep only a short-lived reference
        # for a new stationary preview, never the old permission to drive.
        if self.lock_id is not None:
            self.recovery = self.sights[-1], self.point
            self.lock_id = self.point = self.aim = self.bearing = None
        if self.recovery is None:
            if self.scale is not None:
                self.invalidate(reason)
                return
        else:
            key = obs["capture"], obs["sequence"]
            if (key[0]-self.recovery[0].capture > REACQUIRE_GAP or
                    self.missed_frame and key[0] < self.missed_frame[0]):
                self.invalidate("人体丢失过久或曝光回退")
                return
            self.missed_frame = key
        self.sights.clear()
        self.estimate = None
        self.problem = reason

    def _confirm(self, sample, base):
        prior, point = self.recovery
        stamp, seq = self.missed_frame
        ack = base.get("last_zero_ack_s")
        if (sample.capture <= stamp or self.last_sequence == seq or sample.sight is None
                or (not self.sights and sample.capture-prior.capture > REACQUIRE_GAP)):
            raise ValueError("无法确认原目标或曝光不连续")
        if (base.get("direction") or base.get("zero_pending") or base.get("requested_wheels") != [0,0]
                or (finite(ack) and sample.capture <= ack)):
            self.sights.clear()
            self.problem = "等待停车确认后的新画面"
            return
        candidate = sample.sight.at_radius(self.scale/sample.height)
        if (overlap(prior.box,sample.box) < .45 or abs(sample.height/prior.height-1) > .15
                or math.dist(candidate[:2],point) > .35):
            raise ValueError("重新出现的人体与原目标不符")
        if not self.sights:
            self.sights.append(sample)
            self.problem = "已找回人体，等待第二次曝光确认"
            return
        prev = self.sights[-1]
        if (sample.capture-prev.capture > FRAME_AGE or overlap(prev.box,sample.box)<.55
                or abs(sample.height/prev.height-1)>.08):
            raise ValueError("重新出现的人体尚不稳定")
        self.sights.append(sample)
        # Normal lock ids are positive command sequences. A new id also fences
        # off delayed start/keepalive and lamp requests using the previous lock.
        self.lock_id = -1-int(sample.capture*1_000_000)
        self.recovery = self.missed_frame = None
        self._locate(sample)
        self.note = "已找回人体并保留标定，请核对目标后重新开始"

    def _direction(self, capture, box, size, layout, tray):
        # Only bearing and light aiming need the gimbal or odometry. Their
        # absence must never prevent a stationary box-scale measurement.
        if self.stationary:
            return None, ""
        if not self.camera_history:
            return None, "仅静止预览，请回中相机两轴后重新标定"
        try:
            pan,pitch = exposure_pose(self.camera_history,capture)
            x,y,yaw = exposure_pose(self.base_history,capture,yaw_index=2)
        except WaitingExposure:
            return None, ""
        w,h = size
        fx = abs(layout["tracking_calibration"]["matrix"][0][0])*180/math.pi
        if not finite(fx) or fx<1:
            raise ValueError("镜头方位标定无效")
        l,t,r,b = box
        origin,ray = camera_ray(pan,pitch,((l+r)/2-w/2)/fx,(t+.32*(b-t)-h/2)/fx,tray)
        ox,oy = rotate(*origin[:2],yaw)
        rx,ry = rotate(*ray[:2],yaw)
        n = math.hypot(rx,ry)
        if n < .15:
            raise ValueError("相机接近竖直，无法判断方位")
        return Sight(capture,(x,y),(x+ox,y+oy,origin[2]),(rx/n,ry/n,ray[2]/n),(b-t)/h,box=box), ""

    def _observe(self, obs, layout, tray, now, after):
        if obs is None or obs.get("target","person")!="person":
            raise WaitingExposure("请选择人体并开启云台跟随")
        stamp,seq = obs.get("capture"),obs.get("sequence")
        if not finite(stamp) or stamp<=after or type(seq) is not int:
            raise WaitingExposure("等待新的人体检测画面")
        repeat = (self.sights or self.recovery) and (stamp,seq)==(self.last_capture,self.last_sequence)
        if not obs.get("fresh") or not 0<=now-stamp<=(CACHED_FRAME_AGE if repeat else FRAME_AGE):
            raise WaitingExposure(f"检测画面延迟 {round(1000*(now-stamp))} ms，等待新画面")
        if repeat or (self.recovery and (stamp,seq)==self.missed_frame):
            return None
        if stamp<=self.last_capture or seq==self.last_sequence:
            raise WaitingExposure("等待下一次曝光")
        size = [obs.get("width"),obs.get("height")]
        if not layout or size!=layout["tracking_calibration"]["size_px"]:
            raise ValueError("画面尺寸与相机标定不符")
        people = obs.get("people") or []
        person = selected_person(obs)
        if person is None:
            if obs.get("selection")=="locked" and obs.get("track_state") in ("lost","ambiguous"):
                raise ValueError("原目标已丢失或多人重叠，请重新选人")
            if obs.get("selection")=="locked" and obs.get("track_state")=="missing":
                raise MissingBox("锁定目标暂时丢失，等待原目标")
            raw, cutoff = obs.get("best_person_score"), obs.get("detector_percent")
            if not people and obs.get("background_rejected"):
                raise MissingBox("已排除疑似背景框，请靠近画面中间并让头脚入镜")
            if not people and finite(raw) and type(cutoff) is int and raw < cutoff/100:
                raise MissingBox(f"人体最高分 {math.floor(raw*1000)/10}% 未达检测最低分 {cutoff}%")
            raise MissingBox("人体框置信度不足" if people else "等待人体进入画面")
        if self.recovery and obs.get("selection")!="locked" and sum(isinstance(p,dict) and p.get("score")==person["score"] for p in people)>1:
            raise ValueError("最高分人体并列，无法确认原目标")
        box = person.get("box")
        if not isinstance(box,(tuple,list)) or len(box)!=4 or not all(finite(v) for v in box):
            raise ValueError("人体框无效")
        l,t,r,b = box
        w,h = size
        if not (2<l<r<w-2 and 2<t<b<h-2):
            raise WaitingExposure("人体框碰到画面边缘，请让头顶和脚底入镜")
        if b-t < .13*h or not .13 <= (r-l)/(b-t) <= .85:
            raise WaitingExposure("人体框太小或比例异常，请正面站直")
        if self.sights:
            prev = self.sights[-1]
            if overlap(prev.box,box)<.20 or abs((b-t)/prev.height-1)>.28:
                raise ValueError("所选人体框跳变，请核对目标")
        sight,reason = self._direction(stamp,tuple(box),size,layout,tray)
        self.last_capture,self.last_sequence = stamp,seq
        return BoxSample(stamp,tuple(box),b-t,(r-l)/(b-t),sight,reason)

    def update(self, base, camera_sample, obs, layout, tray, now, after):
        self.updated = now
        if self.pending and now>=self.pending[0]:
            self.invalidate("标定等待超时")
        offline = not base.get("online")
        if offline!=self.stationary:
            self.invalidate("底盘已断流" if offline else "底盘已恢复")
            self.base_history.clear()
            self.epoch = self.pose = None
            self.stationary = offline
        try:
            if not offline and self.base_pose(base,now) and (self.pending or self.scale is not None):
                raise ValueError("底盘里程参考已改变")
            if self.recovery:
                if now-self.recovery[0].capture > REACQUIRE_GAP+FRAME_AGE:
                    raise ValueError("人体重新确认超时")
            elif self.lock_id is None:
                self.check_stopped(base)
            stamp,cam = camera_sample
            pos = cam.get("position")
            if (cam.get("ready") and cam.get("enabled")==[True,True] and stamp>after and 0<=now-stamp<=.45
                    and isinstance(pos,(list,tuple)) and len(pos)==2 and all(finite(v) for v in pos)):
                add_sample(self.camera_history,stamp,tuple(pos))
            else:
                self.camera_history.clear()
                if self.lock_id is not None or self.recovery:
                    raise ValueError("相机两轴姿态不可用")
            sample = self._observe(obs,layout,tray,now,after)
            if sample is None:
                if self.awaiting_frame(now):
                    self.aim = None
                elif self.lock_id is not None:
                    # Do not count the cached box again. Only update the pose
                    # of the axle relative to the last measured world point.
                    x,y,yaw = self.pose
                    bx,by = rotate(self.point[0]-x,self.point[1]-y,-yaw)
                    self.estimate,self.bearing = math.hypot(bx,by),math.atan2(by,bx)
                return
            if self.recovery:
                self._confirm(sample,base)
                return
            self.sights.append(sample)
            self.problem = ""
            if self.pending:
                self._calibrate()
            elif self.scale is not None:
                self._locate(sample)
        except MissingBox as exc:
            self._miss(obs,str(exc))
        except WaitingExposure as exc:
            if self.scale is not None or self.run_id is not None:
                self.invalidate(str(exc))
            else:
                self.sights.clear()
                self.estimate = None
                self.problem = str(exc)
        except ValueError as exc:
            self.invalidate(str(exc))

    def state(self):
        waiting = self.awaiting_frame(self.updated)
        ready = bool(self.sights and not self.problem and not waiting and not self.stationary
                     and self.sights[-1].sight is not None and len(self.sights)>=2)
        return dict(mode="follow",range_method="box_scale",ready=ready,waiting_frame=waiting,
                    samples=len(self.sights),calibrating=bool(self.pending),
                    recovering=self.recovery is not None,
                    preview_only=self.scale is not None and self.lock_id is None and not self.recovery,
                    calibration_seconds=math.ceil(self.pending[0]-self.updated) if self.pending else None,
                    age_ms=round(1000*(self.updated-self.last_capture)) if self.sights else None,
                    lock_id=self.lock_id,run_id=self.run_id,goal_m=self.goal,reference_m=self.reference_m,speed=self.speed,
                    estimated_m=round(self.filtered(),2) if self.estimate is not None else None,
                    raw_m=round(self.estimate,3) if self.ranging.raw is not None else None,
                    range_rate_m_s=round(self.ranging.rate,3) if self.ranging.rate is not None else None,
                    range_quality=self.ranging.quality,
                    bearing_deg=round(math.degrees(self.bearing),1) if self.bearing is not None else None,
                    motion=self.motion()[1],reason=self.problem,last_stop=self.note)
