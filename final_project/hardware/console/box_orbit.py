"""Supervised known-box orbit trial. Encoder feedback for the console's Pi-local trial.

The seated subject and box stay fixed. Reference pose is the original wheel axle
at the orbit tangent, in the same uninterrupted Roomba odometry epoch.
Only the console owns hardware. No saved leases, no restart after a fault.
"""
import cmath
import math

def require(ok, msg):
    if not ok:
        raise ValueError(msg)

def wrap(deg):
    return (deg+180)%360-180

def pose(b):
    return complex(*b["odom_mm"])/1000, b["heading_deg"]

def look_at_center(center, p, yaw):
    # Project in chassis axes. The pan pivot sits forward of the axle.
    rel = (center-p)*cmath.rect(1,math.radians(-yaw))-complex(.098,.009)
    angle = math.degrees(cmath.phase(rel))
    # During the outside turn, keep the left stop as the subject passes
    # behind us. A wrap across 180 degrees must not whip the ribbon around.
    if angle < -145:
        angle += 360
    return min(90.,max(-90.,angle))

def balance_pivot(wheels, start, counts):
    """Reduce only the leading side of a counter-rotating wheel pair."""
    l,r = wheels
    require(l == -r and l != 0, "转向指令异常")
    dl,dr = [((now-old+32768)%65536-32768) for now,old in zip(counts,start)]
    lead = (dl+dr)*(1 if l>0 else -1)
    # A two-tick dead band. Avoid starving a wheel after common scaling.
    # Neither wheel is accelerated or reversed.
    trim = min(abs(l)//3,max(0,abs(lead)-2))
    if lead>0:
        return (l-trim if l>0 else l+trim),r
    return l,(r-trim if r>0 else r+trim)

class BoxOrbit:
    """Forward-only, circumscribed obstacle sector. All lengths in metres."""
    def __init__(self, origin, tangent, radius, near, far, outer, room, end, *, compact=False, clearance=None):
        require(all(math.isfinite(v) for v in (origin.real,origin.imag,tangent,radius,near,far,outer,room,end)), "nonfinite geometry")
        require(2 <= radius <= 3 and .20 <= near < far <= .75 and .05 <= outer <= .25, "invalid box or orbit")
        self.o, self.u, self.r = origin, cmath.rect(1, math.radians(tangent)), radius
        self.c = origin + 1j*self.u*radius
        self.near,self.far,self.outer,self.end = near,far,outer,end
        self.compact = compact
        self.clearance = clearance
        self.aim_ahead = .003
        # Body radius 18 cm + 5 cm minimum stand-off + tracking reserve.
        self.offset = outer+(.27 if compact else .31)
        self.pass_end = far+(.185 if compact else .145)
        self.join = self.pass_end+(.145 if compact else max(.65, self.offset*1.34))
        if clearance is not None:
            require(compact and .02<=clearance<=.12, "无效的盒边间距")
            # 18 cm chassis radius. The existing 23 cm exclusion plus
            # the measured path uncertainty still applies to real commands.
            self.requested_offset = outer+.18+clearance
            self.offset = max(self.requested_offset,outer+.23+.02)
            self.pass_end = far+.18
            self.join = self.pass_end+.09
            self.aim_ahead = .022
        self.leg = 0
        self.target_offset = self.offset
        require(self.offset+.26 <= room and radius+self.offset <= 3.5, "outside lane too narrow")
        require(self.join+.22 <= end <= 1.85, "no room to rejoin before goal")
        self.room = room
        self.high = -.04
        self.aligning = True
        self.done = False
        self.phase = "起点"
        self.progress = 0.
        self.error = 0.
        self.closest = math.inf
        self.rejoined = False
        self.passed = False

    def polar(self, p):
        z = (p-self.c)/(self.o-self.c)
        return cmath.phase(z)*self.r, abs(p-self.c)-self.r

    def point(self, s, offset):
        return self.c - 1j*self.u*cmath.rect(self.r+offset,s/self.r)

    def gap(self, s, delta):
        # The entire sector inside its outer edge is treated as occupied.
        a = max(0, self.near-s, s-self.far)/self.r
        d = self.r+delta
        return math.hypot(d*math.sin(a),max(0,d*math.cos(a)-self.r-self.outer))

    def profile(self, s):
        t = min(1.,max(0.,(s-self.pass_end)/(self.join-self.pass_end)))
        return self.offset*(1-t*t*(3-2*t))

    def restore_rejoin(self, p, yaw):
        """Only a measured, previously confirmed position on the final arc."""
        s, dr = self.polar(p)
        require(self.compact and self.join < s < self.end-.016 and abs(dr)<.018
                and abs(wrap(yaw-math.degrees(s/self.r)))<=6, "并回后的停车点不符")
        self.passed = self.rejoined = True
        self.leg, self.target_offset, self.aligning = 3,0.,False
        self.phase = "回到原弧"

    def restore_outer(self,p,yaw):
        s,dr=self.polar(p)
        require(self.compact and self.clearance is not None and .05<s<self.pass_end-.05
                and abs(dr-self.offset)<.015 and abs(wrap(yaw-math.degrees(s/self.r)))<7
                and self.gap(s,dr)>.235, "外弧停车点不符")
        self.leg,self.aligning,self.phase=1,False,"沿外弧绕过"
        self.observe(p)

    def observe(self, p):
        s, dr = self.polar(p)
        gap = self.gap(s,dr)
        require(self.high-.032 <= s <= self.end+.037 and s >= -.04, "unexpected progress")
        require(-.055 <= dr <= self.room-.23 and gap >= .23, "clearance boundary")
        if self.compact:
            require(-.035<=p.real<=1.125 and -.525<=p.imag<=.315, "超出短弧场地")
            if self.leg==0:
                require(-.035<=s<=.035, "起步偏离径向通道")
            elif self.leg==1:
                require(abs(dr-self.offset)<.065, "偏离盒外圆弧")
            elif self.leg==2:
                require(self.pass_end-.035<=s<=self.join+.045, "偏离并回通道")
            else:
                require(abs(dr)<.055, "偏离原圆弧")
        elif s>.16:
            require(abs(dr-self.profile(s))<.093, "route deviation")
        if self.passed:
            require(s >= self.far-.025, "reversed past box")
        elif s >= self.far:
            self.passed = True
        if self.rejoined:
            require(abs(dr)<.055, "left original orbit")
        self.high = max(s,self.high)
        return s,dr,gap

    def compact_target(self, s, dr):
        # Pivot without free-rolling through a corner. Advance only after
        # reaching the next surveyed strip. No time-based leg transitions.
        if self.leg == 0 and dr >= self.offset-.017:
            self.leg = 1
        if self.leg == 1 and s >= self.pass_end-.008:
            self.leg = 2
        if self.leg == 2 and dr <= .015:
            self.leg = 3
        self.phase = ("向外避让","沿外弧绕过","向原弧并回","对齐原弧")[self.leg]
        self.target_offset = self.offset if self.leg<2 else 0.
        if self.leg == 0:
            return self.point(.004,self.offset+.027)
        if self.leg == 1:
            return self.point(s+.14,self.offset)
        if self.leg == 2:
            return self.point(self.join+self.aim_ahead,-.027)
        if self.rejoined:
            self.phase = "回到原弧"
        return self.point(s+.145,0.)

    def steer(self, p, yaw):
        s,dr,gap = self.observe(p)
        self.progress, self.error, self.closest = s, dr, min(self.closest,gap)
        tangent = math.degrees(cmath.phase(self.u))+math.degrees(s/self.r)
        bearing = wrap(tangent-yaw)
        if (self.passed and (not self.compact or self.leg==3) and
                self.join-.012 <= s <= self.end-.10 and abs(dr)<=.03 and abs(bearing)<=8):
            self.rejoined = True
        if self.done or s >= self.end-.016:
            require(self.rejoined and abs(dr)<=.03 and abs(self.end-s)<=.032 and abs(bearing)<=8,
                    "goal outside tolerance")
            self.phase, self.done = "终点制动", True
            return 0,0
        require(self.rejoined or s<self.end-.10, "no confirmed rejoin")
        # The first bend leaves the original tangent outward. A run staged
        # in the outer lane enters directly at its projected orbit angle.
        if self.compact:
            target = self.compact_target(s,dr)
        elif s<.105 and dr < self.offset-.075:
            target = self.point(.055,self.offset)
            self.phase = "外侧避让"
        else:
            q = s+.145
            target = self.point(q,self.profile(q))
            self.phase = "回到原弧" if self.rejoined else ("沿外弧绕过" if s<self.pass_end else "向原弧并回")
        err = wrap(math.degrees(cmath.phase(target-p))-yaw)
        if self.compact and self.leg==0 and yaw>75 and err>165:
            err -= 360
        if abs(err)>37:
            self.aligning = True
        if self.aligning and abs(err)>(4 if self.compact else 8):
            # At 65% feedback reduction the 29 mm/s pair rounded to 10
            # and was reported as +/-7 with no rotation. Keep one side at
            # the existing 32 mm/s course cap before feedback and trim.
            rate = 32 if self.compact else 29
            if err<0:
                rate = -rate
            return -rate, rate
        self.aligning = False
        # Pure pursuit in the chassis frame. Common scaling preserves curvature.
        curvature = 2*math.sin(math.radians(err))/max(.085,abs(target-p))
        differential = .235*curvature/2
        # A 25 mm/s taper after common reduction produced two 9 mm/s
        # writes, both quantised to 7 by the base and both wheels stalled.
        # Keep the short course's existing low cap up to its braking point.
        peak = 25 if not self.compact and self.end-s<.08 else 32
        v = peak/(1+abs(differential))
        return round(v*(1-differential)),round(v*(1+differential))

    def state(self):
        offset = self.target_offset if self.compact else self.profile(self.progress)
        return dict(phase=self.phase, direction="ccw", side="外侧", compact=self.compact,
                    progress_cm=round(self.progress*100,1),length_cm=self.end*100,
                    near_cm=self.near*100,far_cm=self.far*100,half_width_cm=self.outer*100,
                    target_cm=round((self.r+offset)*100,1),
                    offset_cm=self.offset*100,start_cm=0,rejoin_cm=round(self.join*100,1),
                    speed_limit=32,rejoined=self.rejoined,finished=False,failure="",
                    brake=self.done, radial_error_mm=round(1000*self.error))

class BoxFace(BoxOrbit):
    def edge_gap(self,p):
        z=(p-self.corner)/self.edge
        return math.hypot(max(0,-z.real,z.real-self.side),max(0,-z.imag,z.imag-self.side))


class MeasuredEdge(BoxFace):
    """One surveyed box at the outside rest point. Plan in its local axes."""
    def __init__(self, origin, heading, gap_cm):
        super().__init__(0j,0.,2.30,.30,.61,.15,.72,1.10,compact=True,clearance=.02)
        self.restore_outer(origin,heading)
        require(type(gap_cm) in (int,float) and 27<=gap_cm<=29,"须在原外弧停车点量取车壳至最近盒角的距离")
        # Bearings of the nearest floor corner and the visible box edge.
        # Median of three ground-plane projections at pan 43, 68, 90 deg.
        self.corner=origin+cmath.rect(.18+gap_cm/100,math.radians(heading+69.1))
        self.edge=cmath.rect(1.,math.radians(heading+22.7))
        self.side=.20
        self.standoff=.18+.02+.015
        self.join=.87
        self.near=self.polar(self.corner)[0]
        self.far=self.polar(self.corner+self.side*self.edge)[0]
        self.leg=0
        self.aligning=True
        self.phase="斜向靠近盒边"
        self.start=origin

    def observe(self,p):
        if not hasattr(self,"edge"):
            return super().observe(p)
        s,dr=self.polar(p)
        gap=self.edge_gap(p)
        require(self.high-.025<=s<=self.end+.032 and .12<=s and
                -.04<=dr<=.43 and .14<=p.real<=1.125 and -.43<=p.imag<=.315,"离开已核对的并回区")
        require(gap>=.20,"达到实测盒边保护界限")
        if self.rejoined:
            require(abs(dr)<.04,"偏离原圆弧")
        self.high=max(s,self.high)
        self.passed=self.passed or s>=self.far+.10
        return s,dr,gap

    def compact_target(self,s,dr):
        p=self.point(s,dr)
        z=(p-self.corner)/self.edge
        begin=self.corner-1j*self.standoff*self.edge
        if self.leg==0 and abs(p-begin)<.045:
            self.leg=1
        if self.leg==1 and z.real>=self.side+.025:
            self.leg=2
        if self.leg==2 and s>=self.join-.025 and dr<=.033:
            self.leg=3
        self.phase=("斜向靠近盒边","沿实测盒边","向原弧并回","对齐原弧")[self.leg]
        if self.leg==0:
            target=begin
        elif self.leg==1:
            target=begin+(z.real+.105)*self.edge
        elif self.leg==2:
            target=self.point(self.join+.035,0.)
        else:
            if self.rejoined:self.phase="回到原弧"
            target=self.point(s+.12,0.)
        self.target_offset=self.polar(target)[1]
        return target

class SurveyedStart(BoxFace):
    """Stationary box mapped from the start, in tangent / inward axes."""
    def __init__(self):
        super().__init__(0j,0.,2.30,.30,.61,.15,.72,1.10,compact=True,clearance=.02)
        # Floor corners from the -88 and -65 degree views at pitch 24.
        # Enclose both estimates, including the slightly open lid.
        self.corner=complex(.36,-.018)
        self.edge=cmath.rect(1.,math.radians(15))
        self.side=.20
        self.standoff=.220
        self.join=.87
        self.exit=self.point(self.join,0)
        far=self.corner+self.side*self.edge
        self.near=min(self.polar(k)[0] for k in (self.corner,self.corner+.20j*self.edge))
        self.far=max(self.polar(k)[0] for k in (far,far+.20j*self.edge))
        # Tangent, fillet, straight side, fillet, tangent back to the orbit.
        enter=cmath.phase(self.corner)-math.asin(self.standoff/abs(self.corner))
        leave=cmath.phase(self.exit-far)+math.asin(self.standoff/abs(self.exit-far))
        along=cmath.phase(self.edge)
        require(-math.pi/2<enter<along<leave<math.pi/2,"无可用贴边切线")
        self.path=[0j]
        for center,lo,hi in ((self.corner,enter,along),(far,along,leave)):
            self.line(center-1j*cmath.rect(self.standoff,lo))
            count=math.ceil((hi-lo)*self.standoff/.004)
            for i in range(1,count+1):
                self.path.append(center-1j*cmath.rect(self.standoff,lo+(hi-lo)*i/count))
        self.line(self.exit)
        self.offset=max(self.polar(p)[1] for p in self.path)
        self.outer=self.offset-self.standoff
        self.target_offset=0.
        self.index=0

    def line(self,dest):
        a=self.path[-1]
        count=math.ceil(abs(dest-a)/.004)
        self.path.extend(a+(dest-a)*i/count for i in range(1,count+1))

    def observe(self,p):
        s,dr=self.polar(p)
        gap=self.edge_gap(p)
        require(self.high-.025<=s<=self.end+.032 and -.03<=s and
                -.04<=dr<=.36 and -.03<=p.real<=1.125 and -.31<=p.imag<=.315,"离开已核对的贴边区域")
        require(gap>=.20,"达到实测盒边保护界限")
        if self.leg==3:
            require(abs(dr)<.05,"偏离原圆弧")
        else:
            stop=min(len(self.path),self.index+28)
            self.index=min(range(self.index,stop),key=lambda k:abs(self.path[k]-p))
            require(abs(self.path[self.index]-p)<.048,"偏离贴边路线")
        self.high=max(s,self.high)
        self.passed=self.passed or s>=self.far+.10
        return s,dr,gap

    def compact_target(self,s,dr):
        p=self.point(s,dr)
        if self.leg!=3 and abs(p-self.exit)<.025:
            self.leg=3
            self.aligning=True
        if self.leg==3:
            self.phase="回到原弧" if self.rejoined else "对齐原弧"
            self.target_offset=0.
            return self.point(s+.12,0.)
        z=(p-self.corner)/self.edge
        self.phase="切向靠近" if z.real<-.035 else ("沿盒边绕过" if z.real<=self.side+.035 else "向原弧并回")
        target=self.path[min(self.index+26,len(self.path)-1)]
        self.target_offset=self.polar(target)[1]
        return target


def scenario(course="outside"):
    if course=="edge":
        return SurveyedStart()
    if course=="tight":
        return BoxOrbit(0j,0.,2.30,.30,.61,.15,.72,1.10,compact=True,clearance=.02)
    if course=="short":
        # New surveyed start facing the seated person. x points along the
        # original tangent, y points to the centre. Keep clear of the cabinet.
        return BoxOrbit(0j,0.,2.30,.265,.55,.15,.72,1.10,compact=True)
    require(course=="outside", "未知试验场地")
    # Original measured radius, estimated obstacle envelope and tangent.
    return BoxOrbit(complex(-.007,.013),-2.6,2.30,.215,.56,.17,.785,1.80)

def simulate(plan, p, yaw, dt=.08, gains=(1.,1.)):
    trace = []
    for i in range(round(130/dt)):
        l,r = plan.steer(p,yaw)
        trace.append((round(i*dt,3),p.real,p.imag,yaw,plan.progress,plan.error,plan.phase,l,r))
        if plan.done:
            return trace
        l,r = l*gains[0],r*gains[1]
        da = math.degrees((r-l)*dt/235)
        p += cmath.rect((r+l)*.0005*dt,math.radians(yaw+da/2))
        yaw += da
    raise ValueError("preview did not converge")

class Trial:
    """Single, supervised launch from a surveyed rest pose. No per-leg commands."""
    def __init__(self, b, data, now):
        require(data.get("checked") is True and data.get("epoch")==b.get("odom_epoch")
                and data.get("encoders")==b.get("encoders") and b.get("online")
                and b.get("requested_wheels")==[0,0] and not b.get("direction")
                and b.get("mode")==b.get("passive_mode"), "起点或里程已变")
        self.epoch = b["odom_epoch"]
        self.start = self.last = self.progress_at = now
        self.start_pose, self.initial_heading = pose(b)
        self.baseline = self.start_pose, self.initial_heading
        ref = data.get("survey")
        require(isinstance(ref,list) and len(ref)==3 and all(type(v) in (float,int) and math.isfinite(v) for v in ref),
                "缺少实测起点")
        self.origin, self.heading = complex(*ref[:2])/1000,ref[2]
        self.track_person = data.get("track_person") is True
        course = data.get("course","outside")
        self.tight = course in ("tight","edge")
        self.wait_at = self.wait_counts = self.wait_still = None
        self.waits = 0
        outer = data.get("outer_rest") is True
        if course=="edge":
            require(self.track_person and ref==[0,0,90] and not outer and not data.get("checkpoint")
                    and not data.get("turn_only") and not data.get("rejoined") and data.get("edge_gap_cm") is None,
                    "贴边整程只能从已核对的原弧起点开始")
        if outer:
            require(self.tight and data.get("checkpoint")==b.get("encoders") and
                    not data.get("turn_only"), "未核对外弧停车点")
        if course=="tight":
            require(self.track_person and not data.get("rejoined"),
                    "新场地需重新对准人体，不能续跑旧记录")
            if data.get("checkpoint") and not outer:
                require(data.get("turn_only") is True and abs(self.origin)<=.012 and 10<=self.heading<=80,
                        "只允许恢复经核对的起步转向")
        self.route = scenario(course)
        self.pan = look_at_center(self.route.c,self.origin,self.heading)
        preview = scenario(course)
        if outer:
            self.route=MeasuredEdge(self.origin,self.heading,data.get("edge_gap_cm"))
            preview=MeasuredEdge(self.origin,self.heading,data.get("edge_gap_cm"))
        joined = data.get("rejoined") is True
        if joined:
            require(data.get("checkpoint") and data["checkpoint"]==b.get("encoders"),"缺少停车点")
            self.route.restore_rejoin(self.origin,self.heading)
            preview.restore_rejoin(self.origin,self.heading)
        s,dr,_ = self.route.observe(self.origin)
        self.route.progress, self.route.error = s,dr
        if self.route.compact:
            if joined:
                require(self.route.rejoined,"缺少并回记录")
            elif data.get("checkpoint") and not outer:
                require(data["checkpoint"]==b.get("encoders") and abs(s)<=.032
                        and abs(dr)<.025 and -95<=self.heading<85, "转向停车点已变")
            elif not outer:
                require(ref == [0,0,90], "须从面向圆心的原弧起点重新摆车")
        else:
            require(.0 <= s <= .11 and .40 <= dr <= .52 and -100<=self.heading<=-65, "不在试验外弧起点")
        simulate(preview,self.origin,self.heading)
        self.run = data["seq"]
        self.started = False
        self.failure = ""
        self.finished = False
        self.brake_at = self.still_at = self.still_counts = None
        self.turn_start = self.origin
        self.turn_counts = None
        self.prev = None

    def update(self, b, data, now, frame_age_ms=0):
        require(not self.failure and not self.finished and data.get("run")==self.run, "试验按压已失效")
        require(0 <= now-self.last < .32 and now-self.start<115, "试验看护超时")
        require(b.get("online") and b.get("odom_epoch")==self.epoch and 0<=b["age_ms"]<200
                and not b["stop_unconfirmed"], "底盘回包中断或里程已变")
        require((not b["guard"] or ((self.route.done or self.wait_at is not None) and b["zero_pending"]))
                and not b["arc_guard"] and not b["bump"] and not b["near"] and not b["wall"]
                and not b["charger"] and not b["virtual_wall"] and not any(b["cliff"]) and not b["overcurrent"]
                and len(b["near_signals"])==6 and max(b["near_signals"])<155,
                b["arc_guard"] or b["guard"] or "底盘保护信号异常")
        require(max(map(abs,b["requested_wheels"]))<=41, "车身轮速请求超限")
        if self.route.done:
            require(not b["direction"] and now-self.brake_at<2., "终点停车未确认")
        elif self.wait_at is not None:
            require(not b["direction"] and now-self.wait_at<1.8, "等待新画面超时")
        elif self.started:
            require(not b["zero_pending"], "行驶中收到停车请求")
            require(b["direction"]=="arc", "底盘已停车，不自动重启")
        else:
            require(not b["zero_pending"] and b.get("encoders")==data.get("encoders") and not b.get("direction"), "起点已移动")
        loc,a = pose(b)
        p = self.origin+(loc-self.start_pose)*cmath.rect(1,math.radians(self.heading-self.initial_heading))
        yaw = self.heading+wrap(a-self.initial_heading)
        if self.prev:
            yaw = self.prev[1]+wrap(yaw-self.prev[1])
        require(-.035<=p.real<=1.73 and -.56<=p.imag<=.745 and -108<=yaw<=102, "离开已检查范围")
        if self.prev:
            require(abs(p-self.prev[0])<.045 and abs(wrap(yaw-self.prev[1]))<10, "里程不连续")
        self.prev = p,yaw
        self.pan = look_at_center(self.route.c,p,yaw)
        if abs(loc-self.baseline[0])>.003 or abs(wrap(a-self.baseline[1]))>.7:
            self.baseline, self.progress_at = (loc,a), now
        require(now-self.progress_at<2.4, "底盘无进展")
        self.last,self.started = now,True
        if self.tight and not self.route.done:
            require(0<=frame_age_ms<1400,"识别画面中断")
            if self.wait_at is None and frame_age_ms>=680:
                self.wait_at = now
                self.wait_counts = self.wait_still = None
                self.waits += 1
                return 0,0
            if self.wait_at is not None:
                # Planned standstill only. No stale image can produce a
                # movement. Preserve the original pivot, centre and endpoint.
                if (b["zero_pending"] or b["guard"] or b["requested_wheels"]!=[0,0]
                        or b.get("sent_wheels")!=[0,0] or b["mode"]!=b["passive_mode"]
                        or (b.get("last_zero_ack_s") or 0)<self.wait_at):
                    self.wait_counts=None
                    return 0,0
                if b["encoders"]!=self.wait_counts:
                    self.wait_counts,self.wait_still=list(b["encoders"]),now
                    return 0,0
                if now-self.wait_still<.15 or frame_age_ms>550 or now-frame_age_ms/1000<=self.wait_at:
                    return 0,0
                self.wait_at=None
        wheels = self.route.steer(p,yaw)
        if self.route.done:
            # Re-evaluate the actual pose while coasting. A stop request alone
            # must never set detour_finished, even if the client disconnects.
            if self.brake_at is None:
                self.brake_at = now
            elif (not b["zero_pending"] and not b["guard"] and b["requested_wheels"] == [0,0]
                  and b.get("sent_wheels") == [0,0] and b["mode"] == b["passive_mode"]
                  and (b.get("last_zero_ack_s") or 0) >= self.brake_at):
                if self.still_counts != b["encoders"]:
                    self.still_counts, self.still_at = list(b["encoders"]), now
                elif now-self.still_at >= .45:
                    self.finished = True
                    self.route.phase = "终点停稳"
            else:
                self.still_counts = None
            return 0,0
        require(max(map(abs,wheels))<=32 and sum(wheels)>=0, "轮速越界")
        if self.route.aligning:
            if self.turn_start is None:
                self.turn_start = p
            require(abs(p-self.turn_start)<.025, "原地转动时平移过大")
            if self.turn_counts is None:
                self.turn_counts = tuple(b["encoders"])
            wheels = balance_pivot(wheels,self.turn_counts,b["encoders"])
        else:
            self.turn_start = None
            self.turn_counts = None
        return wheels

    def state(self):
        d = self.route.state()
        if self.wait_at is not None:
            d.update(phase="停车等新帧",brake=True)
        d.update(frame_waits=self.waits)
        d.update(failure=self.failure,blocked=bool(self.failure or self.route.done),
                 finished=self.finished and not self.failure)
        return dict(mode="arc", direction="ccw" if self.started and not d["blocked"] else None,
                    radius_m=self.route.r, estimated_m=round(self.route.r+self.route.error,3),
                    sweep_deg=round(math.degrees(self.route.progress/self.route.r),2),
                    detour=d, trial=self.run, last_stop=self.failure)
