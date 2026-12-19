"""Deterministic single-writer controller shared by ROS, tests and the simulator."""
from collections import deque
from math import atan2, sin, cos, hypot, pi, radians, log, copysign, isfinite
from statistics import median

from field import clamp, wrap, crossed
from learned import validate
from visual import Fusion
from tail import WheelTail,exit_heading
from closing import ClosingWall
from wheel_stream import PivotStream
from panels import normalize
from references import References,consensus
import recovery
from speeds import values
import deadline
import station
import resume
from junction import assess,dock_link

ZERO=(0.,0.)


def camera_observation(hw, tag, xyz, age):
    """Translation of a tag centre in optical frame -> planar body observation."""
    x,y,z=xyz
    if not all(map(isfinite,xyz)) or z<=0 or abs(x)>.46*z or abs(y)>.30*z:
        return None
    a,b,_,i,j,k,w=hw['base_from_camera']
    scale=hw['range_scale'].get(tag,.9)
    u=scale*((1-2*(j*j+k*k))*x+2*(i*j-k*w)*y+2*(i*k+j*w)*z)
    v=scale*(2*(i*j+k*w)*x+(1-2*(i*i+k*k))*y+2*(j*k-i*w)*z)
    t=radians(hw['optical_yaw_trim_deg'])
    return tag,a+u*cos(t)-v*sin(t),b+u*sin(t)+v*cos(t),age


class Navigator:
    # Historical snapshots restored without calling __init__ all start at X.
    station_start=None
    return_view=None
    exit_pending=False
    pivot_origin=None
    pivot_peak=0.
    pivot_review=False
    turn_path=0.
    forward_integral=0.
    idle_path=0.
    turn_radians=0.
    heading_check=None
    return_bend=None
    view_used=False

    @property
    def speed(self):
        return values(self.h)

    def __init__(self,field,hw,route,*,profile=None,trial=False,probe=False,straight=None,panels=None,from_station=None,back_cm=0.):
        self.panels=panels
        self.tail=WheelTail()
        self.field,self.h,self.route=field,hw,route
        self.x,self.y,yaw=route['start']
        self.yaw=radians(yaw)
        self.i=0
        self.station_start=station.start_plan(route,from_station,back_cm)
        if self.station_start:
            if probe or profile is not None or not trial:
                raise ValueError('Station start is for survey/trial practice only')
            self.x,self.y,self.yaw=self.station_start['pose']
            self.i=self.station_start['leg']-1
        self.trial=trial
        self.straight=trial and not self.station_start
        self.start_views=[]
        self.launch_residuals=[]
        self.launch_adjustment=None
        self.start_origin=None
        self.start_hold=None
        self.track_break=0.
        self.straight_fix=None
        self.probe=probe
        if probe and not trial:
            raise ValueError('probe requires trial')
        self.cautious=True
        self.map_gap=self.field.clear(self.x,self.y)-self.h['radius']
        self.last_support=0.
        self.path_s=0.
        self.spin_travel=0.
        self.dock_origin=None
        self.return_anchor=None
        self.state='observe' if trial else 'drive'
        self.reason=''
        self.prev=None
        self.stream=PivotStream()
        self.events=[]
        self.time=self.enter=self.still=self.progress_time=0.
        self.uncertainty=.018
        self.vision='none'
        self.obs=deque(maxlen=18)
        self.poses=deque(maxlen=25)
        self.used=0
        # Historical per-channel gains are used only in the obstacle layer.
        self.ratios=list((straight or {}).get("ratios",[1.]*6))
        self.distance_scale=1.
        self.turn_scale=1.
        self.scale_samples=[]
        self.profile=None
        if profile is not None:
            if trial:
                raise ValueError('Trial must not reuse a prior calibration')
            self.profile=validate(profile,hw)
            self.distance_scale=profile["distance_scale"]
        self.initial_distance_scale=self.distance_scale
        self.filter=Fusion(self.pose,field,hw,self.distance_scale)
        if panels:
            # The surveyed west tag is fixed, not another movable filter degree of freedom.
            self.filter.P[7][7]=0.
            self.turn_scale=self.filter.X[4]=panels['spin']
            self.filter.P[4][4]=panels['spin_spread']**2
        self.visual_lock=False
        self.refs=References()
        self.observed_panels=set()
        self.touch_count=0
        self.last_relief=-10.
        self.reset_leg()
        if self.station_start:
            # Explicit placement prior, never a camera fix or a completed dock.
            self.return_anchor=(self.pose,0.,self.leg['to'],self.station_start['distance_m'])
            self.transition('turn','operator placed at station')
            self.events[-1]['placement']=self.station_start

    def reset_leg(self):
        self.refs.clear_leg()
        self.heading_check=None
        self.closing=ClosingWall() if getattr(self,"panels",None) else None
        self.join_plan=None
        self.station_contact=None
        self.return_pivot=None
        self.return_view=None
        self.return_bend=None
        self.view_used=False
        self.turn_path=0.
        self.forward_integral=0.
        self.pivot_origin=self.prev
        self.pivot_peak=0.
        self.pivot_review=False
        self.pivot_trace=None
        self.departure=None
        self.view_run=None
        self.retry=None
        self.leg=self.route['legs'][self.i]
        self.exit_pending=bool(self.i and self.leg.get('tag'))
        # The A exit panel belongs to the outgoing road. Only a completed
        # turn can open its exposure window, including after a retry.
        self.exit_panel_after=(float('inf') if self.i>=2 and
                               self.route['legs'][self.i-2].get('dock')=='A'
                               and self.leg.get('tag') else None)
        self.angle=self.leg['angle']
        self.c,self.s=cos(self.angle),sin(self.angle)
        if getattr(self,'panels',None) and self.leg.get('tag') and not self.filter.fixed_yaw:
            # Each panel has a different measured angular residual. Marginalize
            # the previous residual, retaining pose, wheel gains and position covariance.
            f=self.filter
            if self.leg.get('tag')=='5' and self.tail.anchor and self.tail.stage==self.i and not self.leg.get('finish'):
                # Preserve Tag 3's learned optical angle and its full joint
                # covariance for an independent view of that SAME panel.
                from copy import deepcopy
                self.tail.reverse_filter=deepcopy(f)
                if (getattr(self,'turn_relocked',False) and self.tail.checks
                        and self.tail.checks[-1].get('projected_return')):
                    # A bend-specific curvature learned after a yaw mismatch
                    # is not a steering bias for the opposite direction.
                    # Keep pose and covariance. Re-estimate on the return.
                    for hyp in (f,self.tail.reverse_filter):
                        hyp.X[5]=0.
                    self.turn_relocked=False
            f.X[6]=0.
            for k in range(len(f.X)):
                f.P[6][k]=f.P[k][6]=0.
            fit=self.panels['panels'].get(self.leg['tag'])
            f.P[6][6]=(max(.022,1.4826*fit['bearing_mad']) if fit else .022)**2
        self.escape=0
        self.escape_stamp=None
        self.release_frames=0
        self.travel=0.
        self.wheel_run=0.
        self.front_target=self.field.ray(*self.leg['to'],self.c,self.s)
        self.metric_views=[]
        self.wheels=deque(maxlen=25)
        self.loop_anchor=None
        self.loop_views=deque(maxlen=7)
        self.reacquiring=(self.i>=2 and 'dock' in self.route['legs'][self.i-2]
                          and self.leg.get('tag') is not None)
        self.last_exposure=None
        self.exit_views=deque(maxlen=4)
        self.stationary_views=deque(maxlen=18)
        self.exit_still_since=None
        self.best=100.
        self.progress_time=self.time
        self.sensor_history=deque(maxlen=3)
        self.obs.clear()
        self.vision='none'
        self.tag_shift=0.
        self.mode='track'
        self.detour=None
        self.conflicts=deque(maxlen=4)
        self.recheck_used=False
        self.refresh_at=None
        self.approach_checked=False
        self.checking_spur=False
        self.recheck_views=[]
        self.recheck_rejected=0
        self.tag_residual=None
        self.wall_views=deque(maxlen=10)
        self.wall_history=deque(maxlen=48)
        self.range_guard=None
        self.realign_used=False
        self.steering_limit=None
        self.guard_info=None
        self.corner_plan=None
        self.corner_origin=None
        self.link_heading=None
        self.decision=None
        self.parallel_side=0
        self.side_shift=None
        self.relief=None
        self.trail=deque(maxlen=60)
        self.search_sign=0
        self.rolling_pass=None
        self.side_peak=None
        self.blind_entry=None
        self.exit_scan=None
        self.pivot_reference=None
        self.lateral_odom=0.
        self.edge_hint=None
        self.leg_fixes=0
        self.spin_travel=0.
        self.settle=None
        self.reset_alignment()

    def reset_alignment(self):
        self.pulses=0
        self.brake_until=0.
        self.kick_until=0.
        self.kick_speed=0.
        self.kick_error=None
        self.no_response=0
        self.trim_stage=0
        self.progress_mark=None
        self.turn_info=None

    @property
    def pose(self):
        return self.x,self.y,self.yaw

    @property
    def drive_path(self):
        # Gross odometry remains the source for safety, covariance and slip.
        return self.path_s-self.idle_path

    def advance_filters(self,t,ds,da):
        raw=(t,ds/self.distance_scale,da/self.turn_scale)
        self.filter.advance(*raw)
        other=getattr(self.tail,'reverse_filter',None)
        if other is not None:
            if self.leg_fixes or not self.tail.stage or self.leg.get('tag')!='5':
                self.tail.reverse_filter=None
            else:other.advance(*raw)

    def wanted_tag(self):
        if getattr(self,'exit_panel_after',None) is not None:
            if self.state not in ('drive','replan','observe','confirm','realign','relief_forward') or self.time<self.exit_panel_after:
                return None
        if self.return_view:
            return self.return_view['tag'] if self.state=='look_fix' else None
        return self.leg.get('tag')

    def transition(self,state,reason=''):
        self.state,self.reason,self.enter=state,reason,self.time
        if state in ('turn','square','realign','inspect_exit','corner_entry','join_turn','view_turn','look_turn','look_back'):
            self.spin_origin=self.prev
        self.events.append(dict(t=round(self.time,3),leg=self.i+1,state=state,reason=reason,
                                pose=self.pose,dock=self.leg.get('dock')))
        self.settle=None
        if state in ('turn','square','realign','view_turn','look_turn','look_back'):
            self.spin_travel=0.
            self.reset_alignment()
        if state=='dwell':
            self.dock_origin=self.prev[:3] if self.prev else None
        return ZERO

    def replan(self,reason,kind='path'):
        if self.return_view:return station.review_view(self,reason)
        return resume.request(self,reason,kind)

    def stop(self,reason):
        result=self.transition('fault',reason)
        if self.decision:
            self.events[-1]['decision']=self.decision
        if self.range_guard:
            self.events[-1].update(guard=self.guard_info,errors=self.errors())
        return result

    def errors(self):
        u,v=self.leg['to']
        return ((u-self.x)*self.c+(v-self.y)*self.s,
                (u-self.x)*self.s-(v-self.y)*self.c, wrap(self.yaw-self.angle))

    def shift(self,along,left):
        self.x+=along*self.c-left*self.s
        self.y+=along*self.s+left*self.c

    def quarantine_bearing(self):
        """Isolate a displaced landmark only when independent wall geometry agrees."""
        rem,cross,e=self.errors()
        if (self.state!='drive' or 'dock' in self.leg or self.leg.get('finish')
                or self.leg_fixes<5 or self.path_s-self.last_support>.65 or self.uncertainty>.035
                or not .21<self.front_target<.275 or not .05<rem<.32
                or abs(cross)>.035 or abs(e)>.12 or len(self.wall_views)<8):
            return False
        # A temporal window does not represent a fixed displacement.
        # Grow a contiguous suffix until the camera baseline is reached.
        # Keep every intervening frame (including bad ones). A new segment
        # cannot borrow old evidence across a tag dropout or a pause.
        views=list(self.wall_views)
        history=list(self.wall_history)
        if history and views[-1]==history[-1][0]:
            for view,s in reversed(history[:-len(views)]):
                if views[0][1]-views[-1][1]>=.115: break
                if views[0][0]-view[0]>.48 or self.path_s-s>.24: break
                views.insert(0,view)
        stamps,depth,dr,plane,along=zip(*views)
        # Perspective changes with range. A fixed bias along a flat wall
        # projects to the same wall coordinate from multiple camera poses.
        # Validate the long baseline by overlapping recent windows. The
        # continuous trace must also be corroborated by travelled distance.
        elapsed=stamps[-1]-stamps[0]
        span=depth[0]-depth[-1]
        if len(history)<len(views):
            return False
        wheel=history[-1][1]-history[-len(views)][1]
        if (abs(wheel-span)>.025 or wheel<.10 or elapsed>5.0
                or any(stamps[k]-stamps[k-9]>2.7 for k in range(9,len(views)))):
            return False
        if ((len(views)<=10 and elapsed>2.7) or span<.115
                or any(b-a<.045 or b-a>.48 for a,b in zip(stamps,stamps[1:]))
                or max(map(abs,dr))>.037 or max(map(abs,plane))>.035
                or max(along)-min(along)>.030 or abs(median(along))>.20):
            return False
        # Both the printed location and the apparent spot must be on the
        # same continuous end wall, with room for the disc to approach.
        tx,ty=self.field.tags[self.leg['tag']][:2]
        for k in range(6):
            delta=median(along)*k/5
            px,py=tx-self.s*delta,ty+self.c*delta
            if (abs(self.field.clear(px,py))>.003 or
                    self.field.clear(px-.04*self.c,py-.04*self.s)<.035):
                return False
        if min(self.field.clear(self.x+self.c*rem*k/10,self.y+self.s*rem*k/10)
               for k in range(11))<self.h['radius']+.038:
            return False
        self.wall_views=deque(views,maxlen=len(views))
        self.range_guard=(self.path_s,rem,median(along))
        self.last_support=self.path_s
        self.guard_info=dict(tag_plane_m=median(plane),span_m=span,views=len(views))
        self.vision='bearing quarantined'
        self.events.append(dict(t=self.time,leg=self.i+1,state=self.state,pose=self.pose,
            reason='tag bearing isolated, camera plane and wheel baseline confirmed',measurement=self.tag_residual,
            lateral_bias_m=median(along),range_span_m=span,view_count=len(views),elapsed_s=elapsed,conflicts=list(self.conflicts)))
        return True

    def pivot_recheck(self,stamp,key,fwd,left,dr,da):
        """Cross-check learned turn gain against the hardware yaw calibration.
        Compare both against the same exposures, with the same EKF gates.
        """
        from copy import deepcopy
        f=self.filter
        yaw,raw,start=self.pivot_reference
        if (self.leg_fixes or self.state not in ('drive','replan') or self.conflicts or self.travel>.005
                or self.path_s-start>.018 or self.exit_still_since is None
                or stamp<max(self.enter,self.exit_still_since) or stamp!=f.last
                or self.time-self.enter>=8. or abs(dr)>.045 or abs(da)>.075
                or abs(self.errors()[1])>.035 or not f.scores
                or f.scores[0]>5. or f.scores[1]<=5.):
            self.exit_views.clear()
            return False
        baseline=wrap(yaw+wrap(self.prev[2]-raw)*self.h['yaw_gain'])
        shift=wrap(baseline-self.yaw)
        alt=deepcopy(f)
        alt.X[2]=wrap(alt.X[2]+shift)
        if (abs(shift)>.08 or abs(wrap(da-shift))>.016
                or not alt.update_current(key,fwd,left) or alt.scores[1]>=f.scores[1]):
            self.exit_views.clear()
            return False
        if self.exit_views and stamp-self.exit_views[-1][0]>.50:
            self.exit_views.clear()
        self.exit_views.append((stamp,dr,da))
        if len(self.exit_views)<4:
            return False
        times,depths,angles=zip(*self.exit_views)
        if times[-1]-times[0]<.45 or max(depths)-min(depths)>.030 or max(angles)-min(angles)>.016:
            return False
        self.events.append(dict(t=self.time,leg=self.i+1,state=self.state,pose=self.pose,
            reason='stationary pivot odometry verified',tag=key,views=list(self.exit_views),
            prior_scores=f.scores,raw_scores=alt.scores,correction_rad=shift))
        self.filter=alt
        self.yaw=baseline
        self.pivot_reference=None
        self.obs.clear()
        self.obs.extend(self.exit_views)
        return True

    def exit_recheck(self,stamp,key,fwd,left,dr,da):
        """After an unobserved station loop, check a rejected bearing against
        the fixed physical calibration. No driving or threshold escalation.
        Each exposure must pass separately from the same uncorrected prior.
        """
        f=self.filter
        if (not self.reacquiring or self.leg_fixes or f.fixed_yaw or self.conflicts
                or self.exit_still_since is None or stamp<max(self.enter,self.exit_still_since)
                or self.travel>.005 or self.path_s-self.last_support>1.65
                or abs(dr)>.045 or abs(da)>.075 or abs(self.errors()[2])>.08
                or abs(self.errors()[1])>.035 or not f.scores or f.scores[0]>5.
                or f.scores[1]<=5. or abs(f.X[6])<.01):
            self.exit_views.clear()
            return False
        # The live filter has already advanced to this exposure, but rejected
        # the measurement. Fit the alternative at that very same instant.
        alt=f.fixed_camera()
        if (stamp!=alt.last or not alt.update_current(key,fwd,left) or alt.scores[1]>=f.scores[1]
                or abs(alt.innovation[1])>=abs(f.innovation[1])):
            self.exit_views.clear()
            return False
        if self.exit_views and stamp-self.exit_views[-1][0]>.50:
            self.exit_views.clear()
        self.exit_views.append((stamp,dr,da))
        if len(self.exit_views)<4:
            return False
        times,depths,angles=zip(*self.exit_views)
        if (times[-1]-times[0]<.45 or max(depths)-min(depths)>.030
                or max(angles)-min(angles)>.016 or self.time-self.enter>=8.):
            return False
        self.events.append(dict(t=self.time,leg=self.i+1,state=self.state,pose=self.pose,
            reason='station exit fixed camera verified',tag=key,views=list(self.exit_views),
            prior_yaw_rad=f.X[6],prior_scores=f.scores,fixed_scores=alt.scores))
        self.filter=alt
        self.obs.clear()
        self.obs.extend(self.exit_views)
        return True

    def revisit(self,stamp,key,fwd,left,dr,da):
        # Independent heading hypothesis from the just-completed turn.
        # Fit on four exposures. Test three later exposures at the original
        # innovation limits, without fitting their bearings or moving x/y.
        from copy import deepcopy
        f=self.filter
        if not getattr(self,'loop_anchor',None):
            return False
        yaw,encoder,start,incoming=self.loop_anchor
        raw=wrap(self.prev[2]-encoder)*self.h['yaw_gain']
        expected=wrap(yaw+raw)
        # Invert the same optical geometry as Fusion, including the
        # calibrated camera lever arm and any estimated mounting rotation.
        u,v=fwd-f.cx,left-f.cy
        scale=f.X[7+int(key)]
        c,s=cos(f.X[6]),sin(f.X[6])
        bx=f.cx+scale*(u*c+v*s)
        by=f.cy+scale*(v*c-u*s)
        tx,ty=self.field.tags[key][:2]
        if key=='4':
            ty+=f.X[7]
        angle=wrap(atan2(ty-self.y,tx-self.x)-atan2(by,bx))
        correction=wrap(angle-self.yaw)
        views=self.loop_views
        if (self.state not in ('drive','replan') or self.leg_fixes or self.conflicts or self.range_guard
                or self.exit_still_since is None or stamp<max(self.enter,self.exit_still_since)
                or stamp!=f.last or self.time-self.enter>=8.
                or self.path_s-start>.018 or self.travel>.005 or self.uncertainty>.035
                or self.path_s-self.last_support>.45 or abs(self.errors()[1])>.035
                or abs(dr)>.045 or not f.scores or f.scores[0]>5 or f.scores[1]<=5
                or self.pivot_reference or self.reacquiring):
            views.clear()
            return False
        if views and stamp-views[-1][0]>.50:
            views.clear()
        views.append((stamp,dr,correction,fwd,left))
        if len(views)<7:
            return False
        times,depths,angles,_,_=zip(*views)
        if times[-1]-times[0]<.9 or max(depths)-min(depths)>.030 or max(angles)-min(angles)>.016:
            return False
        shift=median(angles[:4])
        # If the full optical shift lacks independent support, test the
        # hardware yaw prediction instead. It was fixed before seeing the
        # first frame. Never count these frames as fixes for that branch.
        realign=any(abs(wrap(self.yaw+b-self.angle))>.12 or
                    abs(wrap(self.yaw+b-expected))>.05*abs(raw) for b in angles)
        if realign:
            shift=wrap(expected-self.yaw)
            if (not self.panels or self.state!='drive' or self.join_plan or self.view_run
                    or self.relief or self.detour or self.search_sign or self.range_guard
                    or abs(shift)>min(.08,.05*abs(raw)) or shift*median(angles)<=0
                    # Confirm the estimate independently of actuator deadband.
                    # align() alone decides whether a motor pulse is needed.
                    or abs(wrap(expected-self.angle))>.12
                    or self.field.clear(self.x,self.y)-self.h['radius']<.035+self.uncertainty):
                return False
        checks=[]
        for _,_,_,u,v in (list(views) if realign else list(views)[4:]):
            alt=deepcopy(f)
            alt.X[2]=wrap(alt.X[2]+shift)
            if not alt.update_current(key,u,v,joint=True) or alt.scores[1]>=f.scores[1]:
                return False
            checks.append(alt.scores)
        if realign:
            from tail import restart_motion
            restart_motion(self,{})
            self.turn_relocked=True
            # Replacing the yaw estimate invalidates its old correlations.
            # Carry the observed model disagreement as squared uncertainty
            # *after* all seven tests at the original covariance have passed.
            for j in range(len(f.X)):
                if j!=2:f.P[2][j]=f.P[j][2]=0.
            f.P[2][2]+=shift**2
            self.yaw=expected
            f.X[2]=wrap(f.X[2]+shift)
            self.loop_anchor=None
            self.obs.clear()
            self.stationary_views.clear()
            self.exit_views.clear()
            self.exit_still_since=None
            self.exit_panel_after=float('inf')
            self.exit_pending=True
            self.transition('turn','turn odometry verified, realign for fresh views')
            self.events[-1].update(tag=key,incoming=incoming,views=list(views),verification=checks,
                    correction_rad=shift,optical_rad=median(angles),prior_scores=f.scores,
                    route_error_rad=wrap(expected-self.angle))
            return False
        self.events.append(dict(t=self.time,state=self.state,leg=self.i+1,pose=self.pose,
            reason='return junction verified',incoming=incoming,tag=key,views=list(views),
            prior_scores=f.scores,verification=checks,correction_rad=shift,raw_yaw=expected))
        # Apply only the verified heading. Do not teleport or tune camera/scale.
        self.yaw=wrap(self.yaw+shift)
        f.X[2]=wrap(f.X[2]+shift)
        self.obs.clear()
        self.obs.extend(v[:3] for v in list(views)[4:])
        self.loop_anchor=None
        self.progress_time=self.time
        return True

    def tag_update(self,obs):
        self.tag_residual=None
        if (getattr(self,'join_plan',None) or self.state=='replan' or self.heading_check and self.heading_check['phase']=='verify') and obs and self.time-obs[3]<self.enter:
            return
        if not obs or self.state not in ('drive','observe','confirm','realign','relief_forward','replan'):
            return
        key,fwd,left,age=obs
        if getattr(self,'exit_panel_after',None) is not None and self.time-age<self.exit_panel_after:
            self.vision='exposure before exit turn completed'
            return
        if (key!=self.leg.get('tag') or not all(map(isfinite,(fwd,left,age)))
                or not -.03<=age<=.38 or not .37<fwd<3.8):
            self.exit_views.clear()
            self.vision='rejected'
            return
        if self.last_exposure is not None and self.time-age<=self.last_exposure+.035:
            self.vision='duplicate'
            return
        self.last_exposure=self.time-age
        # Compare to the past pose, never to the position at receipt.
        _,x,y,a=min(self.poses,key=lambda p:abs(self.time-age-p[0]))
        tx,ty=self.field.tags[key][:2]
        dx,dy=tx-x,ty-y
        dist=hypot(dx,dy)
        dr=dist-hypot(fwd,left)
        da=wrap(atan2(dy,dx)-a-atan2(left,fwd))
        self.tag_residual=dict(tag=key,predicted_m=dist,observed_m=hypot(fwd,left),
                               range_error_m=dr,bearing_error_rad=da,age_s=age)
        u=x+fwd*cos(a)-left*sin(a)-tx
        v=y+fwd*sin(a)+left*cos(a)-ty
        plane=u*self.c+v*self.s
        along=-u*self.s+v*self.c
        self.tag_residual.update(wall_normal_m=plane,wall_tangent_m=along)
        self.wall_views.append((self.time-age,dist,dr,plane,along))
        self.wall_history.append((self.wall_views[-1],self.path_s))
        if self.range_guard:
            self.vision='bearing quarantined'
            if abs(dr)>.075 or abs(plane)>.060 or abs(along-self.range_guard[2])>.065:
                self.replan('new contradiction during guarded approach','vision')
                self.events[-1].update(measurement=self.tag_residual)
            return
        if abs(dr)>.075+.085*dist or abs(da)>.18 or abs(wrap(a-self.angle))>.21:
            self.exit_views.clear()
            self.vision='outlier'
            self.obs.clear()
            if abs(wrap(a-self.angle))<.16 and (abs(dr)>.35 or abs(da)>.30):
                self.conflicts.append((self.time,dr,da))
                if (len(self.conflicts)==4 and self.time-self.conflicts[0][0]<1.65
                        and self.time-self.conflicts[0][0]>.25):
                    _,ds,angles=zip(*self.conflicts)
                    if max(ds)-min(ds)<.14 and max(angles)-min(angles)<.09:
                        if self.quarantine_bearing():
                            return
                        # A mixed depth stream is not a license to drive. Brake
                        # and obtain a new stationary consensus only when two
                        # recent, geometrically sound views contradicted the burst.
                        rem,cross,e=self.errors()
                        good=sum(abs(d)<.15 and abs(p)<.15 and abs(s)<.07
                                 for _,_,d,p,s in list(self.wall_views)[-4:])
                        # A burst of bad ranges interleaved with geometrically
                        # consistent views is ambiguous even at the finish.
                        # Require sufficient wall standoff for a fresh view
                        # after braking. The finish gate is unchanged.
                        room=(self.leg.get('finish') and rem>0 and
                              self.field.ray(self.x,self.y,self.c,self.s)>.41)
                        # Intermittent depth bursts must be rechecked while
                        # stationary. Require two good independent views among
                        # the recent samples, and stop on any repeat conflict.
                        burst=[q for q in self.wall_views if q[0]>=self.conflicts[0][0]-.38]
                        interleaved=(len(burst)>=6 and sum(abs(q[2])<.15 and abs(q[3])<.15 and abs(q[4])<.07 for q in burst)>=2)
                        if (not self.recheck_used and self.state=='drive' and not self.range_guard
                                and self.leg_fixes>=5 and self.path_s-self.last_support<.15 and self.uncertainty<.025
                                and (room or rem>.35) and abs(cross)<.025 and abs(e)<.08 and (good>=2 or interleaved)
                                and min(map(abs,ds))>.35 and max(map(abs,angles))<.06
                                and not self.leg.get('dock') and (room or not self.leg.get('finish'))):
                            self.recheck_used=True
                            self.recheck_at=self.path_s
                            self.transition('depth_brake','mixed tag depths, require stationary confirmation')
                            self.events[-1].update(conflicts=list(self.conflicts))
                            return
                        self.replan('consistent tag/map conflict','vision')
                        self.events[-1].update(measurement=self.tag_residual,conflicts=list(self.conflicts))
            return
        while self.conflicts and self.time-self.conflicts[0][0]>1.65:
            self.conflicts.popleft()
        depth=hypot(left,fwd)*(self.refs.provisional or 1.)
        if self.straight and not self.straight_fix and self.i==0 and abs(da)<.085 and abs(dist-depth)<.18:
            stamp=self.time-age
            if not self.start_views or stamp-self.start_views[-1][0]>.045:
                self.start_views.append((stamp,depth,dist,da))
        if abs(wrap(a-self.angle))<.21:
            check_pair=bool(getattr(self,'loop_anchor',None) and not self.leg_fixes)
            if not self.filter.observe(self.time-age,key,fwd,left,joint=check_pair):
                if check_pair:self.tag_residual['joint_score']=getattr(self.filter,'joint_score',None)
                if (self.reacquiring or self.pivot_reference) and not self.leg_fixes:
                    self.obs.clear()
                check=self.pivot_recheck if self.pivot_reference else self.exit_recheck
                if not (check(self.time-age,key,fwd,left,dr,da)
                        or self.revisit(self.time-age,key,fwd,left,dr,da)):
                    self.vision='realigning for fresh views' if self.state=='turn' else 'filter outlier'
                    return
            else:
                self.exit_views.clear()
                self.refs.remember(self,self.time-age,key,fwd,left,a,dr,da)
                if (not self.i and key=='3' and getattr(self,'panels',None)
                        and self.travel<.10 and self.launch_adjustment is None
                        and not self.conflicts and abs(da)<.085 and self.leg['angle']==pi/2):
                    # A depth scale and an initial longitudinal displacement
                    # are ambiguous at a single tag. Test repeated independent
                    # exposures against the observed launch intercept before
                    # allowing a large start discrepancy to become a scale.
                    self.launch_residuals.append(dr)
                    if len(self.launch_residuals)>=5:
                        residual=median(self.launch_residuals)
                        spread=median(abs(v-residual) for v in self.launch_residuals)
                        self.launch_adjustment=0.
                        if .035<abs(residual)<=.085 and spread<self.h['dock_tolerance']/2:
                            delta=clamp(residual,.055)
                            if self.field.clear(self.x,self.y+delta)>self.h['radius']+.045:
                                self.launch_adjustment=delta
                                self.y+=delta
                                self.filter.X[1]+=delta
                                self.filter.X[10]-=delta/max(.37,fwd-self.filter.cx)
                                self.events.append(dict(t=self.time,leg=1,state=self.state,pose=self.pose,
                                    reason='Tag 3 launch range discrepancy',shift_m=delta,
                                    residual_m=residual,mad_m=spread))
                # Only EKF-accepted frames can vote. A rejected exposure
                # must never be counted retrospectively as a valid fix.
                self.obs.append((self.time,dr,da))
                if (self.state in ('drive','replan') and not self.leg_fixes and self.i>0 and self.travel<.005
                        and self.time-age>=max(self.enter,self.still) and not self.reacquiring
                        and not self.pivot_reference):
                    self.stationary_views.append((self.time-age,dr,da))
        self.vision='collecting'
        # Use independent exposure consensus, not three consecutive frames.
        # Use exposure-aligned residuals across a stable straight
        # baseline. Only physical odometry may certify a stationary robot.
        baseline=(self.state=='drive' and self.visual_lock and not self.reacquiring
                  and not self.pivot_reference and (self.straight_fix or self.start_hold is not None)
                  and self.travel>=.005)
        since=self.track_break if baseline else self.still
        static=self.time-since>.35 and (self.state in ('observe','confirm','replan') or baseline
                or self.refresh_at is not None and self.leg_fixes==self.refresh_fixes
                or self.checking_spur or self.travel<.005)
        window=6.0 if static else 1.3
        group=[(d,a) for t,d,a in self.obs if self.time-t<=window and
               (not static or t>=since) and abs(d-dr)<=.085 and abs(a-da)<=.065]
        # Preserve a coherent ordinary fix. At a scattered stationary
        # junction, use a maximum support group and a later held-out vote.
        if len(group)>=3:
            rs,angles=zip(*group)
            if max(angles)-min(angles)>.065 or max(rs)-min(rs)>.085:
                d0,a0=median(rs),median(angles)
                group=[(d,b) for d,b in group if abs(d-d0)<=.0425 and abs(b-a0)<=.0325]
                if len(group)<3 or (dr,da) not in group:
                    self.vision='scatter'
                    group=[]
        if len(group)<3:
            if (not static or self.leg_fixes or self.state not in ('drive','replan') or not self.i
                    or self.conflicts or self.reacquiring or self.pivot_reference or self.travel>.005):
                return
            stamp=self.time-age
            recent=[r for r in self.stationary_views if r[0]>=max(self.still,self.enter,stamp-6.)]
            fit=consensus(recent)
            if (not fit or fit[-1][0]!=stamp or 2*len(fit)<=len(recent)
                    or (self.vision=='scatter' and len(fit)<4) or fit[-1][0]-fit[-2][0]<.035):
                return
            self.events.append(dict(t=self.time,leg=self.i+1,state=self.state,pose=self.pose,
                reason='stationary consensus verified',views=fit,available=len(recent)))
        self.visual_lock=self.filter.count>=3
        self.used+=1
        self.last_support=self.path_s
        self.leg_fixes+=1
        self.loop_anchor=None
        # Estimate distance scale from two disjoint camera clusters, never from
        # the commanded length or from an inferred IR wall distance.
        if abs(da)<.09 and abs(wrap(a-self.angle))<.12:
            stamp,wheel=min(self.wheels,key=lambda w:abs(w[0]-(self.time-age)))
            if abs(stamp-(self.time-age))<.055:
                self.metric_views.append((wheel,fwd*cos(a-self.angle)-left*sin(a-self.angle)))
        self.vision='accepted'
        self.exit_pending=False
        self.pivot_reference=None
        self.reacquiring=False
        self.uncertainty=max(.012,self.uncertainty*.94)
        if (self.state=='confirm' or self.checking_spur) and self.leg_fixes-self.fix_start>=4:
            # Four post-brake fixes and the posterior's largest planar
            # principal deviation bound position at this stationary junction.
            P=self.filter.P
            largest=(P[0][0]+P[1][1]+hypot(P[0][0]-P[1][1],2*P[0][1]))*.5
            self.uncertainty=max(.012,3*max(largest,0.)**.5)


    def gap(self,power):
        return clamp(self.h['ir_decay']*log(self.h['ir_peak']/max(power,1)),.16)

    def check_straight(self):
        """Confirm the current start, never copy a prior pose or odometry scale."""
        views=self.start_views
        if len(views)<6 or self.time-views[-1][0]>.5 or self.leg_fixes<6 or not self.start_origin:
            return False
        # Add launch observations from the first few centimetres with
        # wheel motion compensated, to reject a biased initial burst.
        early=[v for v in views if self.start_origin[0][2]-v[2]<.10]
        if len(early)<3: return False
        late=[v for v in views if v[0]>early[-1][0] and early[0][2]-v[2]>=.10
              and (self.time-v[0]<=1.4 or self.start_hold and v[0]>=self.start_hold+.3)]
        late=late[-6:]
        if len(late)<3:
            return False
        expected=median(v[2] for v in early)-median(v[2] for v in late)
        def bias(group):
            offsets=sorted(v[1]-v[2] for v in group)
            trim=max(1,len(offsets)//5)
            core=offsets[trim:-trim]
            return sum(core)/len(core)
        observed=expected+bias(early)-bias(late)
        rem,cross,e=self.errors()
        if (not .10<=expected<=.32 or abs(observed-expected)>.055
                or abs(cross)>.035 or abs(e)>.09
                or self.conflicts or self.uncertainty>.035
                or self.field.clear(self.x,self.y)<self.h['radius']+.045
                or not .46<=sum(self.field.ray(self.x,self.y,-q*self.s,q*self.c) for q in (-1,1))<=.56):
            return False
        self.refs.provisional=None
        self.straight_fix=dict(method='visual',verified=True,observed_m=observed,
                               predicted_m=expected,views=len(views))
        self.events.append(dict(t=self.time,leg=1,state=self.state,pose=self.pose,
                                reason='straight start verified',reference=self.straight_fix))
        return True

    def approach_window(self,rem):
        # Begin sharing the heading budget while a conflicting wall bearing
        # is being evaluated. Do not wait until the fourth camera exposure.
        return self.range_guard is not None or (
            bool(self.conflicts) and .21<self.front_target<.275 and .0<rem<.32
            and not self.leg.get('dock') and not self.leg.get('finish'))

    def guard_motion(self,rem,cross,e,velocity,rate):
        start,budget,_=self.range_guard
        if (self.path_s-start>budget+.025 or abs(cross)>.042
                or self.uncertainty>.042 or self.path_s-self.last_support>1.15):
            return self.replan('guarded approach lost support','vision')
        # Only heading is recoverable by rotating a circular base. No new
        # translation budget, pose reset or synthetic camera fix is allowed.
        if self.state=='realign':
            if abs(e)>.32:
                return self.replan('guarded yaw uncontrolled','path')
            if self.time-self.enter<.25 or abs(velocity)>.012:
                if self.time-self.enter>1.:
                    return self.stop('failed to stop')
                return ZERO
            return self.align(e,rate)
        if abs(e)>.16 or (rem<=.018 and abs(e)>.12):
            if self.realign_used or abs(e)>.32:
                return self.replan('guarded approach lost support','vision')
            self.realign_used=True
            return self.transition('realign','brake and restore approach heading')
        return None

    def corner_exit(self,*,merge=False):
        """Stationary geometry interface, also used by the older regressions."""
        d=assess(self,[0.]*6,[False]*6,0.,after_brake=True)
        if d['action']!='turn' or (abs(self.errors()[2])>.16 and not merge):
            return None
        return d['turn_rad'],d['exit_margin_m']

    def plan_corner(self,z,flags,rem,e,left,right,velocity,*,allow_inspection=False,merge=False):
        """Compatibility entry for recorded-state tests. The live path uses arbitrate."""
        d=assess(self,z,flags,velocity)
        if d['action']=='unavailable' or (d.get('inspect_exit') and not allow_inspection):
            return False
        self.commit_corner(d)
        return True

    def commit_corner(self,d):
        self.corner_plan=d
        d['brake_rate_rad_s']=getattr(self,'body_rate',0.)
        self.transition('settle','brake for direct dock approach' if d['action']=='dock_link'
                        else 'brake for exit inspection' if d['inspect_exit']
                        else 'brake for planned junction pivot')
        self.events[-1].update(corner=d)
        return ZERO

    def continuous_lane(self):
        # A broadside reading means something different in a through
        # corridor than near the edge of a branch. Check both map edges
        # for one diameter ahead. No sensor is used to estimate position.
        r=self.h['radius']
        for sign in (-1,1):
            dx,dy=-sign*self.s,sign*self.c
            here=self.field.ray(self.x,self.y,dx,dy)
            if here>2*r:
                return False
            for step in (r,2*r):
                ahead=self.field.ray(self.x+step*self.c,self.y+step*self.s,dx,dy)
                if abs(here-ahead)>1.e-5:
                    return False
        return True

    def clear_opening(self,rem,sign):
        # A receding edge near an intersection is open space. Do not
        # demand two continuous walls beyond the braking horizon.
        if self.approach_window(rem) or self.detour or self.conflicts:
            return False
        if abs(self.errors()[2])>.16 or self.uncertainty>.042 or self.leg_fixes<3:
            return False
        length=min(2*self.h['radius'],rem)
        for k in range(9):
            t=length*k/8
            for shift in (0.,sign*min(.020,.15*t)):
                x=self.x+t*self.c-shift*self.s
                y=self.y+t*self.s+shift*self.c
                if self.field.clear(x,y)<self.h['radius']+.018+self.uncertainty:
                    return False
        return True

    def arbitrate(self,z,flags,rem,cross,e,speed,rate,velocity):
        """Motion-only interface. Route state and stopping belong to tick()."""
        self.decision=None
        if getattr(self,'closing',None):
            departure=self.closing.drive(self,z,flags,rem,cross,e,speed,rate)
            if departure is not None:return departure
        # A side-to-diagonal transition gets one wheel-measured departure.
        # Keep processing the route and the camera on every drive tick.
        if self.rolling_pass:
            sign,origin,lateral,budget=self.rolling_pass
            if (self.travel-origin>=.20 or rem<=.08 or self.range_guard or
                    any(flags[2:4]) or max(z[2:4])>66 or
                    any(flags[k] for k in ((0,1) if sign>0 else (4,5)))):
                self.rolling_pass=None
            else:
                advanced=self.travel-origin
                left=budget-sign*(self.lateral_odom-lateral)
                room=self.field.ray(self.x,self.y,-sign*self.s,sign*self.c)-self.h['radius']-.012
                desired=sign*min(.40,atan2(max(0.,min(left,room)),.024))
                w=clamp(3.*wrap(desired-e-.18*rate),min(self.speed['tracking_radps'],self.h['max_w']))
                self.mode='escape_left' if sign>0 else 'escape_right'
                self.decision=dict(action='rolling_pass',side=sign,advanced_m=advanced,
                                   remaining_m=left,bearing_rad=desired)
                return min(speed,self.speed['tight_arc_mps']),w
        if self.detour and self.travel>self.detour[1]:
            self.detour=None
        cmd=self.steer(z,flags,rem,cross,e,speed,rate,velocity)
        return cmd

    def seek_opening(self,z,flags,left,right):
        # No verified forward trajectory: actively rotate, keeping the chosen
        # direction through beam crossings. Progress and yaw come from odom.
        if not self.search_sign:
            bias=(z[3]-z[2])/66+int(flags[3])-int(flags[2])+right-left
            self.search_sign=(1 if self.detour[0]>0 else -1) if self.detour else (1 if bias>=0 else -1)
        self.decision=dict(action='seek_opening',sign=self.search_sign)
        self.mode='seek_opening'
        return 0.,self.search_sign*min(self.speed['search_radps'],self.h['max_w'])

    def steer(self,z,flags,rem,cross,e,speed,rate=0.,velocity=0.):
        """Commit to an escape until the base has actually moved away."""
        left=max(z[0]/58,z[1]/38,1.35 if any(flags[:2]) else 0.)
        right=max(z[5]/58,z[4]/38,1.35 if any(flags[4:]) else 0.)
        front=max(z[2:4])
        # A step projecting into the lane appears in an oblique beam before
        # either centre beam sees it. Commit to an offset despite beam dropout.
        # Gain normalization magnifies ADC noise on insensitive oblique
        # receivers. Confirm low-amplitude edge hints on a later IR frame.
        j=1 if z[1]>=z[4] else 4
        edge=z[j]>21
        if not edge:
            self.edge_hint=None
        elif not self.edge_hint or self.edge_hint[0]!=j:
            self.edge_hint=(j,self.time)
        credible=edge and (z[j]*self.ratios[j]>=14 or flags[j] or self.time-self.edge_hint[1]>=.11)
        if edge and not credible:
            speed=min(speed,self.speed['edge_hint_mps'])
        if (not self.detour and credible and rem>.33 and abs(e)<.22
                and self.field.ray(self.x,self.y,self.c,self.s)>.46):
            side=1 if z[4]>z[1] else -1
            offset=.059*side
            free=min(self.field.clear(self.x+t*self.c-(offset-cross)*self.s,
                                      self.y+t*self.s+(offset-cross)*self.c)
                     for t in (.10,.20,.30))
            if free>self.h['radius']+.012 and side*cross<.032 and max(z[0],z[5])<100:
                self.detour=(side*.58,self.travel+.45,offset)
                self.escape=0
        if front>66 or any(flags[2:4]):
            # Project a nearby obstacle into the lane. Search both sides for
            # a collision-free arc for the whole disc, retaining the chosen side.
            obstacles=[]
            for j in (2,3):
                if z[j]<=66 and not flags[j]:
                    continue
                a=e+radians(self.h['ir_angles'][j])
                d=self.h['radius']+self.gap(z[j])
                obstacles.append((d*cos(a),d*sin(a)))
            def clears(angle):
                for ox,oy in obstacles:
                    projected=max(0.,ox*cos(angle)+oy*sin(angle))
                    if hypot(ox-projected*cos(angle),oy-projected*sin(angle))<self.h['radius']+.014:
                        return False
                return True
            options=[]
            for side in (1,-1):
                if self.detour and self.detour[0]*side<0:
                    continue
                if (left if side>0 else right)>1.2:
                    continue
                for mag in (.18,.30,.45,.62,.78):
                    angle=mag*side
                    if not clears(angle):
                        continue
                    margin=min(self.field.clear(self.x+t*cos(self.angle+angle),
                                                self.y+t*sin(self.angle+angle))
                               for t in (.04,.08,.12,.16,.20))
                    if margin>self.h['radius']+.018:
                        options.append((margin-.05*mag,angle))
            if not options:
                return self.seek_opening(z,flags,left,right)
            angle=max(options)[1]
            self.detour=(angle,self.travel+.32,copysign(.061,angle))
            self.escape=0
        elif self.search_sign and not self.detour:
            # Rotation alone can move an observed frontal obstruction into
            # the diagonal beam. Keep turning while it is still there.
            trailing=4 if self.search_sign>0 else 1
            if flags[trailing] or z[trailing]>38 or (credible and j==trailing):
                return self.seek_opening(z,flags,left,right)
        self.search_sign=0
        if self.blind_entry is not None and not self.detour:
            # Midpoint of the two wheel predictions minimizes worst-case
            # lateral error. No IR-dependent position correction.
            e=wrap(e+self.blind_entry)
            cross+=self.forward_integral*sin(self.blind_entry)
        if self.detour:
            target=clamp(atan2(self.detour[2]-cross,.046),abs(self.detour[0]))
            if self.detour[1]-self.travel<.30 and min(z[0],z[5])>90:
                target=clamp((z[5]-z[0])*.00042,.15)
            elif abs(cross)>.050:
                target=clamp(target,.115)
            self.mode='bypass'
            speed=min(speed,self.speed['detour_mps'])
            if max(z[0],z[5])>490 and ((z[0]>z[5])==(target>0)):
                target=0.
        else:
            target=clamp(atan2(-cross,max(.11,min(.32,rem+.03))),.23)
            self.mode='track'
        power=max(left,right)
        # A side return constrains motion while the obstacle is present.
        # The former fixed 65 mm commitment could be renewed indefinitely.
        if self.escape_stamp!=self.ir_stamp:
            self.escape_stamp=self.ir_stamp
            if power>=1. and not self.detour:
                self.escape=-1 if left>right else 1
                self.release_frames=0
            elif self.escape and power<.86:
                self.release_frames+=1
                # A rotation can hide the wall for several frames without
                # translating. Release the committed manoeuvre by wheel
                # progress, with a finite run-out even on biased odometry.
                committed=(self.side_shift is not None and
                           self.travel-self.side_shift[2]<2*self.h['radius'] and
                           self.escape*(self.lateral_odom-self.side_shift[0])<self.side_shift[1]-.002)
                if self.release_frames>=2 and not committed:
                    self.escape=0
        rolling=False
        if self.escape!=self.parallel_side or self.detour:
            self.parallel_side=0
            self.side_shift=None
        if self.escape and not self.detour:
            sign=self.escape
            near=left if sign<0 else right
            side=0 if sign<0 else 5
            oblique=1 if sign<0 else 4
            native=max(z[side]*self.ratios[side]/58,z[oblique]*self.ratios[oblique]/38)
            hard=flags[side] or flags[oblique] or native>=1.
            # A normalized-only hint must not continually push the robot
            # farther off the route. Avoid a turn into the object, then
            # parallel it. Strong or confirmed returns take priority.
            lateral_only=(not any(flags) and max(z[1],z[4])<=21 and max(z[2:4])<=66
                          and z[side]*self.ratios[side]<260 and not self.range_guard
                          and not self.leg.get('dock') and not self.leg.get('finish'))
            if (lateral_only and not self.parallel_side and hard and self.travel>=2*self.h['radius']
                    and rem>2*self.h['radius'] and self.continuous_lane()):
                self.parallel_side=sign
            parallel=lateral_only and self.parallel_side==sign
            # A broadside obstruction may stay in the beam while the robot
            # turns. Commit to one wheel-measured translation in the lane.
            # Losing the digital flag during a turn does not mean we moved.
            outer=z[side]*self.ratios[side]
            # One controller owns an entire side encounter. A stronger
            # reading from that same side must not select a pivot controller.
            # Other-side / frontal hazards and a real oblique obstruction
            # retain priority. Side and diagonal returns request motion only.
            opposite=left if sign>0 else right
            other_diag=1 if sign>0 else 4
            # Seeing the far wall as well limits the lateral request.
            # It must not relinquish steering to the pivot controller.
            paired=(opposite>=1. and self.side_shift is not None and not flags[5-side])
            # A weaker echo on the same diagonal must not repeatedly
            # disarm a side manoeuvre. An independently occupied diagonal
            # retains priority, as do all forward triggers.
            side_dominant=(z[side]/58>z[oblique]/38 and hard)
            lane_side=((opposite<1. or paired) and z[other_diag]<=21 and front<=66
                       and not any(flags[2:4]) and not flags[oblique]
                       and (z[oblique]<38 or side_dominant) and not self.range_guard
                       and not self.leg.get('dock') and not self.leg.get('finish')
                       and self.blind_entry is None)
            if (self.side_shift is None and lane_side and (flags[side] or outer>=260)
                    and self.travel>=2*self.h['radius'] and rem>self.h['radius']
                    and (self.continuous_lane() or self.clear_opening(rem,sign))):
                budget=max(0.,min(.020,.035-sign*cross))
                self.parallel_side=sign
                self.side_shift=(self.lateral_odom,budget,self.travel)
            if self.side_shift is not None and lane_side:
                start,budget,origin=self.side_shift
                moved=sign*(self.lateral_odom-start)
                due=max(0.,min(budget-moved,.035-sign*cross))
                # A finite wheel displacement alone cannot certify clearance.
                # Replan within the available opposite-side space, tapering
                # at the exit. Do not re-anchor the budget on every reading.
                along=max(0.,self.travel-origin)
                pressure=max(0.,1.-260./max(260.,outer))
                reserve=self.h['radius']+.018+self.uncertainty
                room=min(self.field.ray(self.x+t*self.c,self.y+t*self.s,
                         -sign*self.s,sign*self.c)-reserve for t in (0.,.10,.20))
                room=max(0.,min(room,.059-sign*cross))
                if paired:
                    room=0.
                extra=min(room,.12*min(.15,pressure*.32)*min(1.,along/.04),
                          max(0.,rem-2*self.h['radius']))
                target=sign*max(min(.12,atan2(min(room,due),.12)),atan2(extra,.12))
                self.decision=dict(action='side_shift',side=sign,budget_m=budget,
                                   moved_m=moved,remaining_m=due,bearing_rad=target,
                                   available_m=room,pressure=pressure,extension_m=extra)
                # Treat angular velocity as momentum. At zero translation
                # a pivot alone cannot clear this side, so avoid overshoot.
                parallel=False
                rolling=True
            elif parallel:
                # A single side return can request finite displacement, not
                # a permanent yaw. Roll off smoothly and hold parallel once
                # that displacement has been made, regardless of ADC gain.
                offset=.018*max(0.,near-1.)/max(1.,near)
                target=sign*atan2(max(0.,offset-sign*cross),.20)
                self.decision=dict(action='parallel',side=sign,offset_m=offset,
                                   cross_m=cross,bearing_rad=target,native=native)
            elif self.release_frames:
                target=0.
            elif min(left,right)>1.2:
                target=clamp((right-left)*.065,.095)
            elif hard:
                target=sign*min(.32,.083+.049*near)
            else:
                offset=min(.018,.010*max(0.,near-.65))
                target=sign*clamp(max(0.,offset-sign*cross)/.14,.11)
            if (self.blind_entry is not None and not any(flags)
                    and max(z[1],z[4])<=21):
                # A side-only echo may steer away, but cannot keep spending
                # the lateral tolerance of a short blind collection spur.
                spread=self.leg['length']*abs(sin(self.blind_entry))
                room=self.h['dock_tolerance']-.005-spread-sign*cross
                # A weak, gain-amplified side echo cannot erase lateral
                # error already present at the exit of a blind pivot.
                # Preserve the hard/diagonal avoidance channel and never
                # request more return steering than ordinary tracking.
                if (room<0 and not hard and sign*cross>0
                        and self.field.clear(self.x,self.y)>self.h['radius']+.018+self.uncertainty):
                    target=sign*max(atan2(room,max(.11,rem)),atan2(-sign*cross,max(.11,min(.32,rem+.03))))
                else:
                    target=sign*min(max(0.,sign*target),atan2(max(0.,room),max(.11,rem)))
            self.mode='escape_left' if sign>0 else 'escape_right'
            if parallel:
                self.mode='parallel_left' if sign>0 else 'parallel_right'
            speed=min(speed,self.speed['strong_side_mps' if near>2 else 'side_mps'])
        # Side avoidance requests a direction, not an unbounded turn.
        # Intersect with the original arrival cone and lateral budget. A
        # planned front bypass cannot be flattened into a blocked straight.
        limited=self.approach_window(rem)
        if limited:
            lo=max(-.12,atan2(-.035-cross,max(rem,.018)))
            hi=min(.12,atan2(.035-cross,max(rem,.018)))
            requested=target
            if lo>hi:
                target=clamp(atan2(-cross,max(rem,.018)),.12)
            else:
                target=max(lo,min(hi,target))
            if self.escape and self.escape*target<0 and power>=1.:
                target=0.
        # When a strong side return moves into a diagonal beam, keep
        # translating away. Select a continuous heading, not a brake state.
        # A route-relative target prevents accumulating an unbounded yaw.
        if not self.detour and not limited and not self.leg.get('dock') and not self.leg.get('finish'):
            k=4 if right>left else 1
            other=left if k==4 else right
            sign_hint=1 if k==4 else -1
            if flags[k] and other<1. and rem>self.h['radius']:
                free=self.field.ray(self.x,self.y,-sign_hint*self.s,sign_hint*self.c)-self.h['radius']-.012
                extra=min(.12,atan2(max(0.,free),.12))
                target=sign_hint*max(extra,0.)
                speed=min(speed,self.speed['oblique_mps'])
                rolling=True
                sign=sign_hint
                self.decision=dict(action='oblique_arc',side=sign_hint,bearing_rad=target,available_m=free)
        err=wrap(target-e)
        if rolling and not limited:
            # Predict part of the measured response delay. The steering
            # correction can brake yaw without commanding a turn in place.
            # Same two odometry periods as the approach controller below.
            drift=wrap(e+.20*rate*self.turn_scale)
            w=clamp(2.45*wrap(target-drift),min(self.speed['avoid_radps'],self.h['max_w']))
            if abs(err)<=.155 and sign*e>=-.035:
                return min(speed,self.speed['avoid_arc_mps']),w
            # If already pointing away, a return arc can still translate.
            # Check the disc under the current rotation during latency,
            # then under the steering command and a delayed brake.
            if sign*e>0. and sign*err<0. and rem>2*self.h['radius']:
                x,y,a=self.x,self.y,e
                crawl=min(self.speed['oblique_mps'],speed)
                margin=1.
                for k in range(8):
                    da=.05*(rate*self.turn_scale if k<4 else w)
                    dist=.05*(max(crawl,velocity) if k<4 else crawl)
                    x+=dist*cos(self.angle+a+.5*da)
                    y+=dist*sin(self.angle+a+.5*da)
                    a=wrap(a+da)
                    margin=min(margin,self.field.clear(x,y)-self.h['radius'])
                    if sign*a<0.:
                        break
                self.decision.update(arc_gap_m=margin,arc_yaw_rad=a)
                if sign*a>=0. and margin>.018 and abs(a)<pi/2:
                    self.decision['return_arc']=True
                    return crawl,w
            return min(speed,self.speed['tight_arc_mps']),w
        if abs(err)>.155 or (not self.detour and power>4 and abs(err)>.085):
            if self.detour:
                return 0.,copysign(max(self.h['turn_floor'],min(self.speed['tracking_radps'],self.h['max_w'],2.45*abs(err))),err)
            speed=min(speed,self.speed['tight_arc_mps'])
        w=clamp(2.45*err,min(self.speed['tracking_radps'],self.h['max_w']))
        if limited:
            # 10 Hz odometry, 20 Hz control. Account for in-flight rotation
            # before spending the remaining 0.12 rad heading budget.
            coast=e+.20*rate*self.turn_scale
            planned=w
            w=clamp(max((-.12-coast)/.20,min((.12-coast)/.20,w)),min(self.speed['tracking_radps'],self.h['max_w']))
            self.steering_limit=dict(requested=requested,target=target,coast=coast,
                                     planned_w=planned,limited_w=w)
        return speed,w

    def trim(self,e):
        """Escalate only after a complete brake interval with no odometry response."""
        if self.kick_error is not None:
            advance=(self.kick_error-e)*copysign(1.,self.kick_error)
            if advance<-.012 and abs(e)>abs(self.kick_error):
                return self.stop('turn moved opposite command')
            if advance<.0035:
                self.no_response+=1
                self.trim_stage=min(3,self.trim_stage+1)
            else:
                self.no_response=0
                # Reuse the level that broke static friction for this turn
                # only. Back off on a sign change or a large response.
                if self.kick_error*e<0 or advance>.052:
                    self.trim_stage=max(0,self.trim_stage-1)
        if self.pulses>=12 or self.no_response>=6:
            return self.replan('turn stalled','turn')
        self.pulses+=1
        # Preserve the historic pulse ladder when replaying older configs.
        # Current runs start from the measured breakaway pulse below.
        stage=self.trim_stage
        floor=self.h['turn_floor']
        speed=min(self.h['max_w'],max(floor,(self.speed[f'pulse_{stage}_radps'] if stage else floor)))
        duration=min((.05,.10,.15,.20)[stage],.064/speed)
        if getattr(self,'panels',None):
            measured,ticks=self.panels['trim']
            speed=min(self.h['max_w'],max(measured,speed))
            duration=min(.064/speed,max(duration,ticks*.05))
        self.kick_error=e
        self.kick_speed=-copysign(speed,e)
        self.kick_until=self.time+duration
        self.brake_until=self.time+(.27 if not stage and not getattr(self,'panels',None) else duration+.34)
        self.turn_info=dict(at=self.time,attempt=self.pulses,stage=stage,no_response=self.no_response,
                            error_rad=e,omega=self.kick_speed,duration=duration)
        return 0.,self.kick_speed

    def align(self,e,rate,final=False):
        elapsed=self.time-self.enter
        if self.return_view and elapsed>13:return station.review_view(self,'station viewing turn timeout')
        if elapsed>13:
            return self.replan('turn timeout','turn')
        tol=radians(2.25 if not final else 2.0)
        if self.time<self.brake_until:
            if ((self.trim_stage or getattr(self,'panels',None)) and self.time+1.e-6<self.kick_until and abs(e)>tol
                    and e*self.kick_speed<0 and abs(rate)<=.055
                    and abs(e-self.kick_error)<.0035):
                return 0.,self.kick_speed
            self.kick_until=0.
            return ZERO
        if abs(e)<=tol or (abs(rate)>.075 and abs(e+.16*rate)<tol):
            if abs(rate)>.055:
                self.settle=None
                return ZERO
            if self.settle is None:
                self.settle=self.time
            if self.time-self.settle<.24:
                return ZERO
            if self.state=='look_turn':
                return self.transition('look_fix','verify visible exit landmark at rest')
            if self.state=='look_back':
                self.return_view=None
                self.progress_time=self.time
                return self.transition('drive','return to station route after landmark verification')
            if self.state=='view_turn':
                return self.replan(self.retry['reason'],'vision')
            if self.state=='join_turn':
                return self.transition('join_drive','correction bearing verified')
            if self.state=='relief_turn':
                self.relief['quiet']=0
                return self.transition('relief_check','check fresh exit observations')
            if final:
                return self.arrived()
            self.progress_time=self.time
            if self.state=='turn' and self.reacquiring and self.leg.get('tag')=='5':
                # Alignment has already required 240 ms at rest. The first
                # post-turn exposure can precede the next control tick.
                self.exit_still_since=self.time
            if self.state=='turn' and getattr(self,'exit_panel_after',None) is not None:
                self.exit_panel_after=self.time
            if self.exit_scan is not None:
                return self.transition('inspect_exit','turn complete, verify outgoing corridor')
            if self.state=='turn' and self.return_anchor and self.return_pivot is None:
                if not station.finish_pivot(self):
                    return self.stop('unverified departure displacement or heading')
            return self.transition('drive')
        self.settle=None
        if abs(e)>pi-.15 and self.state!='corner_entry':
            # At C cancel the two left turns into and out of the spur.
            # This avoids accumulating another full turn of yaw-scale error.
            clockwise=(self.state=='turn' and self.tail.stage==self.i
                       and self.route['legs'][self.i-1].get('dock')=='C')
            if self.station_start and self.i+1==self.station_start['leg'] and self.state=='turn':
                # Consistent initial pivot for repeatable manual-placement
                # tests. Leave all in-course U-turn choices unchanged.
                clockwise=True
            e=abs(e) if clockwise else -abs(e)
        if abs(e)<.09 or (self.kick_error is not None and abs(e)<=.18):
            return self.trim(e)
        # A raised breakaway threshold can also stop a continuous taper
        # just above the fine-control band. Detect actual lack of progress.
        if self.progress_mark is None or abs(wrap(e-self.progress_mark[1]))>.006:
            self.progress_mark=self.time,e
        elif self.time-self.progress_mark[0]>.55 and abs(rate)<=.055:
            if abs(e)>.18:
                return self.replan('turn stalled','turn')
            return self.trim(e)
        self.kick_error=None
        self.no_response=0
        self.trim_stage=0
        return 0.,-copysign(min(self.h['max_w'],max(self.h['turn_floor'],1.75*abs(e))),e)

    def record_scale(self):
        """One independent visual/wheel scale observation per long segment."""
        q=self.metric_views
        if len(q)<10 or q[-1][0]-q[0][0]<.90:
            return
        k=max(4,len(q)//5)
        # Project each exposure into the straight's axis at exposure time.
        # Use the median of separated pairs, not a target/odom self-fit.
        slopes=[]
        for m in q[:k]:
            for n in q[-k:]:
                if n[0]-m[0]>.70:
                    slopes.append((m[1]-n[1])/(n[0]-m[0]))
        if len(slopes)<8: return
        value=median(slopes)
        if abs(value-1)<.045 and median(abs(x-value) for x in slopes)<.03:
            self.scale_samples.append(value)

    def needs_fix(self):
        # Forecast the same support limits used at the next dock. A junction
        # with a visible distant tag permits another stationary measurement.
        if self.i+1>=len(self.route['legs']): return False
        leg=self.route['legs'][self.i+1]
        if not leg.get('dock') or self.front_target<.38 or self.tail.available(self): return False
        return (self.path_s-self.last_support+leg['length']>.83 or
                self.uncertainty+.030*leg['length']+.004*1.5*pi>.058)

    def save_spur(self):
        """Keep the actual approach fix and wheel origin across a right-angle entry."""
        self.spur=None
        legs=self.route['legs']
        if self.i+2>=len(legs):return
        dst,back=legs[self.i+1:self.i+3]
        if ((self.leg.get('tag'),dst.get('dock')) not in (('6','A'),('3','B'))
                or dst.get('tag') or back['to']!=self.leg['to']
                or abs(abs(wrap(dst['angle']-self.angle))-pi/2)>1e-6
                or not self.panels or not self.prev or not self.visual_lock or self.leg_fixes<3
                or self.conflicts or self.range_guard or self.relief or self.uncertainty>.035
                or self.path_s-self.last_support>.45 or abs(self.errors()[2])>.16
                or hypot(*self.errors()[:2])>self.h['dock_tolerance']):return
        self.spur=dict(leg=self.i+1,tag=self.leg['tag'],fixes=self.leg_fixes,
                       pose=self.pose,odom=self.prev,path=self.path_s,scale=self.distance_scale,
                       last=self.last_support,touches=self.touch_count)

    def verify_spur(self):
        a=getattr(self,'spur',None)
        if (not a or a['leg']!=self.i or self.state!='square' or not self.prev
                or self.conflicts or self.range_guard or self.relief or not self.visual_lock
                or self.touch_count!=a['touches'] or self.uncertainty>.05
                or self.last_support!=a['last'] or self.path_s-a['path']>.85):return False
        sx,sy,sa=self.filter.motion_sigma()
        tol=self.h['dock_tolerance']
        run=self.path_s-a['path']
        chord=hypot(self.prev[0]-a['odom'][0],self.prev[1]-a['odom'][1])*a['scale']
        expected=hypot(self.leg['to'][0]-a['pose'][0],self.leg['to'][1]-a['pose'][1])
        gap=self.field.clear(self.x,self.y)-self.h['radius']
        if (not all(map(isfinite,(sx,sy,sa,chord,run,gap))) or 3*max(sx,sy)>.05
                or sa>.16 or gap<.035+3*max(sx,sy)
                or max(abs(run-expected),abs(chord-expected),abs(run-chord))>tol):return False
        self.events.append(dict(t=self.time,leg=self.i+1,state=self.state,pose=self.pose,
                reason='station wheel path verified',anchor=a,travel=run,chord=chord,
                expected=expected,sigma=[sx,sy,sa],gap=gap))
        return True

    def arrived(self):
        if self.corner_plan and self.corner_plan.get('action')=='dock_link':
            link=dock_link(self)
            if not link or abs(self.body_rate)>.055:
                return self.replan('dock link not verified after braking','path')
            self.corner_plan=link
            return self.next_leg()
        if self.corner_plan:
            self.decision=assess(self,[0.]*6,[False]*6,0.,after_brake=True)
            if self.decision['action']=='rotate_in':
                if (self.state!='settle' or self.time-self.still<=.32 or self.corner_origin
                        or abs(self.body_rate)>.055):
                    return self.replan('unverified corner recovery','path')
                self.corner_origin=(self.yaw,self.prev[2],self.path_s)
                self.corner_plan['inspect_exit']=True
                self.spin_travel=0.
                self.reset_alignment()
                out=self.transition('corner_entry','rotate into verified outgoing turn')
                self.events[-1]['decision']=self.decision
                return out
            if self.decision['action']!='turn':
                return self.replan('junction pose not confirmed after braking','path')
        rem,cross,e=self.errors()
        if self.range_guard:
            start,budget,_=self.range_guard
            if (abs(self.path_s-start-budget)>.025 or abs(cross)>.035 or abs(e)>.12 or abs(rem)>.018
                    or self.uncertainty>.042):
                return self.replan('visual/wheel approach inconsistent','vision')
        self.detour=None
        supported=self.tail.available(self)
        if self.leg['length']>.85 and self.leg_fixes<3 and not supported:
            return self.replan('unconfirmed approach to junction','vision')
        if self.trial and self.leg['length']>1.5:
            self.record_scale()
        if 'dock' in self.leg:
            if hypot(rem,cross)>self.h['dock_tolerance'] or abs(e)>radians(2.):
                return self.replan('dock outside tolerance','path')
            if (self.uncertainty>.05 or self.path_s-self.last_support>.85) and not supported and not self.verify_spur():
                return self.replan('insufficient support at dock','vision')
            # The station has no forward landmark. Retain the outbound pose
            # and odometry only after the original dock checks have passed.
            self.return_anchor=(self.pose,self.path_s,self.leg['origin'],self.leg['length'])
            return self.transition('dwell')
        if self.leg.get('finish'):
            if (not crossed(self.field,self.h,self.x,self.y) or abs(e)>radians(2.)
                    or abs(cross)>.055 or (self.uncertainty>.06 and not supported)):
                return self.replan('rear not clear','path')
            return self.transition('done')
        return self.next_leg()

    def next_leg(self):
        # A long blind loop that needed joint prediction is not a calibration
        # sample. At the verified stationary exit, retain pose and uncertainty
        # but break correlations with pre-dock traction before the next tag.
        if (self.return_anchor and self.return_pivot and not self.leg.get('dock')
                and self.return_pivot.get('joint_at')==self.last_support
                and self.route['legs'][self.i+1].get('tag') and abs(self.body_rate)<=.055
                and not self.conflicts and not self.relief and not self.range_guard):
            from tail import restart_motion
            while self.filter.pending:self.filter.propagate(*self.filter.pending.popleft())
            restart_motion(self,self.return_pivot,'re-estimate wheel response after blind return')
        self.save_spur()
        self.tail.checkpoint(self)
        if 'dock' not in self.leg:
            self.return_anchor=None
        # Keep a second heading prediction only across the measured stationary
        # bend. No map position, route angle or IR value sets that prediction.
        ref=(self.corner_origin or (self.yaw,self.prev[2],self.path_s)) if self.corner_plan else None
        carried_spin=self.spin_travel if self.corner_origin else 0.
        inspect=bool(self.corner_plan and self.corner_plan.get('inspect_exit'))
        # A verified incoming sight line plus the measured bend is enough
        # for a stationary recheck. Never compare to another waypoint.
        incoming=self.leg.get('tag')
        nxt=self.route['legs'][self.i+1]
        outgoing=nxt.get('tag')
        anchor=None
        if (incoming and self.leg_fixes>=3 and self.path_s-self.last_support<=.45
                and not self.conflicts and not self.range_guard and self.prev):
            if (outgoing and outgoing!=incoming and not ref
                    and abs(abs(wrap(self.angle-nxt['angle']))-pi/2)<1.e-6):
                tx,ty=self.field.tags[outgoing][:2]
                dx,dy=tx-self.x,ty-self.y
                d=hypot(dx,dy)
                if (d>.37 and dx*cos(nxt['angle'])+dy*sin(nxt['angle'])>0
                        and self.field.ray(self.x,self.y,dx/d,dy/d)>=d-.003):
                    anchor=(self.yaw,self.prev[2],self.path_s,incoming)
            # Only the separate, missing-image moving search uses history.
            if abs(self.errors()[0])<=self.h['dock_tolerance'] and abs(self.errors()[1])<=.035:
                if not hasattr(self,'observed_panels'):self.observed_panels=set()
                self.observed_panels.add((incoming,self.angle))
        link=self.corner_plan if self.corner_plan and self.corner_plan.get('action')=='dock_link' else None
        self.i+=1
        self.reset_leg()
        if link:
            # Temporary guidance axis through the current centre and the
            # original dock. The final square uses the physical dock axis.
            self.link_heading=link['bearing']
            self.angle=self.link_heading
            self.c,self.s=cos(self.angle),sin(self.angle)
        self.loop_anchor=anchor
        self.pivot_reference=ref
        if inspect:
            self.exit_scan=deque(maxlen=3)
        cmd=self.transition('turn')
        self.spin_travel=carried_spin
        return cmd

    def tick(self,t,odom,raw,flags=(False,)*6,contact=False,tag=None,*,ir_stamp=None,touch=None,
             odom_stamp_ns=None,odom_frames=None,previous_cmd=None,touch_speed_proof=None,watchdog=None):
        tag=normalize(tag,getattr(self,"panels",None),self.h)
        self.time=t
        self.ir_stamp=t if ir_stamp is None else ir_stamp
        if self.state in ('fault','done','probe_done'):
            return ZERO
        if contact:
            if self.state in station.STATES or station.accepts(self,odom):
                touch=touch or 'both'
            else:
                return self.stop('physical bumper')
        if not all(map(isfinite,odom)):
            return self.stop('invalid odometry')
        # Invalid light samples do not control motion. The physical bumper
        # switches and the liveness of their shared ROS stream remain mandatory.
        if len(raw)!=6 or len(flags)!=6 or not all(isfinite(v) and 0<=v<=4095 for v in raw):
            raw,flags=self.h['ir_baseline'],(False,)*6
        if odom_stamp_ns is not None or (getattr(self,'stream',None) and self.stream.mapped):
            try:
                odom=self.stream.read(self,odom,odom_stamp_ns,odom_frames,previous_cmd,touch)
            except ValueError as error:
                result=self.stop(str(error))
                self.events[-1].update(previous=self.stream.raw,current=odom,stamp_ns=odom_stamp_ns)
                return result
            if self.stream.event:
                self.events.append(dict(t=t,state=self.state,leg=self.i+1,pose=self.pose,
                    reason='pivot odometry '+self.stream.event['action'],detail=self.stream.event))
        x,y,a,v,w=odom
        self.body_rate=w*self.turn_scale
        if self.station_start and self.prev is None:
            self.spin_origin=(x,y,a)
        self.steering_limit=None
        ds=da=0.
        if self.prev:
            px,py,pa=self.prev
            da=wrap(a-pa)*self.h['yaw_gain']*self.turn_scale
            ds=hypot(x-px,y-py)*self.h['distance_gain']
            if ds>.055 or abs(da)>.26:
                result=self.stop('odometry jump')
                self.events[-1].update(previous=self.prev,current=odom,translation_m=ds,
                                       rotation_rad=da,twist=[v,w])
                return result
            if (x-px)*cos(pa)+(y-py)*sin(pa)<0:
                ds=-ds
            # Pose, covariance and global path always see every sample. Leg
            # progress and the visual baseline only see translational phases.
            turning=self.state in ('turn','square','realign','inspect_exit','relief_turn',
                       'corner_entry','join_turn','view_turn','look_turn','look_back','look_fix')
            translating=self.state in ('drive','settle','join_drive','relief_forward','depth_brake')
            if translating:self.wheel_run+=ds*cos(self.yaw+da/2-self.angle)
            ds*=self.distance_scale
            if translating:self.lateral_odom+=ds*sin(self.yaw+da/2-self.angle)
            self.x+=ds*cos(self.yaw+da/2)
            self.y+=ds*sin(self.yaw+da/2)
            self.yaw=wrap(self.yaw+da+ds*self.filter.X[5]/self.distance_scale)
            # The legacy speed ramp and carpet steering feed-forward are
            # calibrated to total positive encoder motion. Keep this signal
            # separate from actual drive progress and landmark eligibility.
            self.forward_integral+=max(0.,ds)
            if translating:self.travel+=max(0.,ds)
            self.path_s+=abs(ds)
            if not translating:self.idle_path+=abs(ds)
            if turning:
                self.turn_path+=abs(ds)
                self.turn_radians+=abs(da)
            if self.return_anchor and not self.return_pivot and not self.leg.get('dock'):
                issue=station.departure_motion(self,odom,ds,da,previous_cmd)
                if issue:return self.stop(issue)
            if turning:
                self.spin_travel+=abs(ds)
                # Unsigned encoder travel includes alternating ticks during
                # rotation. It is telemetry, never permission to brake or retry.
                # Departures have their own continuous wheel/pose comparison.
                if not (self.return_anchor and not self.return_pivot) and not self.relief:
                    base=getattr(self,'spin_origin',None)
                    if base and previous_cmd and previous_cmd[0]==0.:
                        drift=hypot(x-base[0],y-base[1])*self.h['distance_gain']*self.distance_scale
                        if (abs(ds)>.00287+self.h['radius']*abs(da) and abs(v)>.029
                                or drift>.035 and abs(self.errors()[1])>.035):
                            return self.stop('unexpected slide during rotation')
            self.uncertainty+=.015*abs(ds)+.004*abs(da)
        self.advance_filters(t,ds,da)
        self.prev=(x,y,a)
        self.poses.append((t,*self.pose))
        self.wheels.append((t,self.wheel_run))
        if self.state=='drive':
            self.trail.append((t,x,y,a))
        if watchdog or getattr(self,'deadline_review',None):
            if touch or not watchdog:return self.stop('watchdog interlock')
            return deadline.review(self,watchdog,odom,odom_stamp_ns,tag,flags,ds,da)
        if self.state in station.STATES:
            return station.advance(self,touch,odom,ds,da)
        if touch is not None and self.leg.get('dock'):
            return station.begin(self,touch,odom)
        in_pass=self.relief is not None and self.state=='relief_forward'
        if self.relief is not None and (touch or not in_pass):
            self.vision='recovery motion'
            self.tag_residual=None
            return recovery.advance(self,touch,odom,ds,da,raw,flags)
        if touch is not None:
            self.tail.fail('bumper contact')
            if getattr(self,'closing',None):self.closing.clear()
            return recovery.begin(self,touch,odom,touch_speed_proof)
        if (self.reacquiring or self.pivot_reference or getattr(self,'loop_anchor',None)) and not self.leg_fixes:
            if self.state not in ('drive','replan') or abs(v)>.012 or abs(w)>.055 or abs(ds)>.001 or abs(da)>.003:
                self.exit_still_since=None
                self.exit_views.clear()
                if getattr(self,'loop_anchor',None):
                    self.loop_views.clear()
            elif self.exit_still_since is None:
                self.exit_still_since=t
        if self.return_view:
            return station.observe_return(self,tag,odom,ds,da)
        tracking_error=0.
        if in_pass:
            self.vision='no new frame'
            # Exclude exposures from preceding recovery pivots.
            if tag and (not isfinite(tag[3]) or not self.relief['view_from']<=t-tag[3]<=t):
                self.vision='exposure before window'
                tag=None
        recovering=self.state=='replan'
        self.tag_update(tag)
        if self.state=='fault' or (self.state=='replan' and not recovering):
            return ZERO
        verified_pass=in_pass and self.leg_fixes>self.relief['view_fixes'] and not self.conflicts
        checked=exit_heading(self,tag,v,w)
        if checked is not None:return checked
        if self.visual_lock and (self.state in ('observe','drive','replan') or verified_pass) and not self.range_guard:
            fx,fy,fa=self.filter.pose()
            dx,dy=fx-self.x,fy-self.y
            tracking_error=hypot(dx,dy)
            # Bounded transfer. A single late frame cannot skip a braking point.
            along=clamp(self.c*dx+self.s*dy,.002)
            side=clamp(-self.s*dx+self.c*dy,.0015)
            self.shift(along,side)
            self.tag_shift+=along
            self.yaw=wrap(self.yaw+clamp(wrap(fa-self.yaw),.004))
            self.distance_scale=self.filter.X[3]
            self.turn_scale=self.filter.X[4]
        if self.state=='fault':
            return ZERO
        powers=[max(0,(p-b)/g) for p,b,g in zip(raw,self.h['ir_baseline'],self.h['ir_gain'])]
        sample=[v/g for v,g in zip(powers,self.ratios)]
        # A repeated control tick is not a fresh sensor observation.
        if not self.sensor_history or self.ir_stamp>self.sensor_history[-1][0]:
            self.sensor_history.append((self.ir_stamp,sample))
        z=[median(u) for u in zip(*(v for _,v in self.sensor_history))]
        if not self.visual_lock or tracking_error>.012 or abs(w)>.055:
            self.track_break=t
        if abs(v)>.012 or abs(w)>.055:
            self.still=t
        # A nominal wall is not a contact sensor. Keep its predicted gap as
        # telemetry only. Avoidance, physical contact and lease checks are live.
        self.map_gap=self.field.clear(self.x,self.y)-self.h['radius']
        if self.state=='replan':
            return resume.advance(self,z,flags,v,w)
        if self.state in ('join_turn','join_drive'):
            return resume.correct(self,z,flags,v,w)
        if in_pass:
            return recovery.advance(self,touch,odom,ds,da,raw,flags)
        if self.state=='inspect_exit':
            # The first view of the branch must be taken *after* alignment.
            # The same timestamp cannot vote twice and the previous heading
            # cannot contribute to the next steering median.
            if (t-self.enter>1.5 or abs(self.errors()[2])>radians(2.25)
                    or abs(self.errors()[1])>self.h['dock_tolerance'] or self.uncertainty>.042):
                return self.replan('junction inspection not confirmed','path')
            if abs(odom[3])>.012 or abs(w)>.055 or abs(ds)>.001 or abs(da)>.003:
                self.exit_scan.clear()
                return ZERO
            # Only odometry certifies the completed pivot.
            if self.exit_scan and t<=self.exit_scan[-1]:
                return ZERO
            self.exit_scan.append(t)
            if len(self.exit_scan)<3:
                return ZERO
            self.exit_scan=None
            if self.leg.get('dock') and not self.leg.get('tag') and self.pivot_reference:
                # There is no camera fix down this spur. Bound the landing
                # point under BOTH the learned and hardware turn gains. This
                # affects guidance only, never the pose or acceptance test.
                start_yaw,start_raw,_=self.pivot_reference
                nominal=wrap(start_yaw+wrap(odom[2]-start_raw)*self.h['yaw_gain'])
                self.blind_entry=wrap(nominal-self.yaw)/2.
            self.progress_time=t
            return self.transition('drive','pivot stationary, resume navigation')
        if self.state=='realign':
            return self.guard_motion(*self.errors(),odom[3],w)
        if self.state=='depth_brake':
            if (t-self.enter>4.5 or self.path_s-self.recheck_at>.028
                    or abs(self.errors()[2])>.12 or abs(self.errors()[1])>.035):
                return self.replan('consistent tag/map conflict','vision')
            if not tag or tag[0]!=self.leg.get('tag'):
                return ZERO
            key,u,vv,age=tag
            stamp=t-age
            if (not all(map(isfinite,(u,vv,age))) or not 0<=age<=.38 or not .37<u<3.8
                    or stamp<max(self.still,self.enter)+.32
                    or self.recheck_views and stamp-self.recheck_views[-1][0]<.105):
                return ZERO
            tx,ty=self.field.tags[key][:2]
            dr=hypot(tx-self.x,ty-self.y)-hypot(u,vv)
            db=wrap(atan2(ty-self.y,tx-self.x)-self.yaw-atan2(vv,u))
            if abs(dr)>.16 or abs(db)>.07:
                self.recheck_views.clear()
                self.recheck_rejected+=1
                if self.recheck_rejected>=2 or abs(db)>.07:
                    return self.replan('consistent tag/map conflict','vision')
                return ZERO
            # A rejection streak ends on an independent, consistent exposure.
            # A bad exposure still breaks the whole acceptance streak. No
            # motion until four consecutive good views, within the deadline.
            self.recheck_rejected=0
            self.recheck_views.append((stamp,dr,db))
            if len(self.recheck_views)>=4:
                times,depths,bearings=zip(*self.recheck_views[-4:])
                if times[-1]-times[0]>=.5 and max(depths)-min(depths)<.085 and max(bearings)-min(bearings)<.055:
                    self.obs.clear()
                    self.conflicts.clear()
                    self.wall_views.clear()
                    self.wall_history.clear()
                    self.progress_time=t
                    self.transition('drive','stationary depth confirmed')
                    self.events[-1].update(checks=self.recheck_views[-4:])
            return ZERO
        if self.state=='observe':
            if (self.straight and (len(self.start_views)<3 or self.leg_fixes<2)
                    and (t<10. or not self.refs.start_candidate(self))):
                return self.replan('start tag not confirmed','vision') if t>=(12. if self.start_views or self.last_exposure is not None else 5.) else ZERO
            if t>=2.8 or (self.used and t>=.7):
                if self.straight:
                    self.start_origin=list(self.start_views)
                return self.transition('turn')
            return ZERO
        if self.state=='dwell':
            rem,cross,e=self.errors()
            if (t-self.still<.2 or hypot(rem,cross)>self.h['dock_tolerance']
                    or abs(e)>radians(2.) or (self.dock_origin and
                    hypot(x-self.dock_origin[0],y-self.dock_origin[1])>.006)):
                return self.stop('motion during dwell')
            if station.released(self):
                return self.next_leg()
            return ZERO
        if self.state in ('turn','view_turn'):
            e=self.errors()[2]
            return self.align(e,w)
        if self.state=='corner_entry':
            # No translation or new waypoint until the original angle gate
            # has passed on fresh odometry. Target the outgoing leg directly.
            e=self.errors()[2]
            turn=self.corner_plan['turn_rad']
            sign=copysign(1.,turn)
            if (abs(v)>.012 or self.path_s-self.corner_plan['at_path_m']>.018
                    or sign*wrap(self.yaw-self.corner_origin[0])<-.012):
                return self.stop('uncontrolled junction rotation')
            if t-self.enter>1.5:
                return self.replan('junction pivot timeout')
            check=assess(self,[0.]*6,[False]*6,0.,after_brake=True)
            if check['action']=='turn':
                # Keep the same pivot through the leg change, without a
                # zero-speed pulse or a second stop on the incoming axis.
                out=self.arrived()
                return self.align(self.errors()[2],w) if self.state=='turn' else out
            if check['action']!='rotate_in':
                self.decision=check
                return self.replan('junction recovery lost support','vision')
            return self.align(wrap(e-turn),w)
        if self.state=='settle':
            if self.corner_plan and self.path_s-self.corner_plan['at_path_m']>.018:
                return self.stop('excess travel during corner brake')
            if t-self.enter>3:
                return self.stop('failed to stop')
            if t-max(self.still,self.enter)>.32:
                if 'dock' in self.leg or self.leg.get('finish'):
                    if getattr(self,'link_heading',None) is not None:
                        self.angle=self.leg['angle']
                        self.c,self.s=cos(self.angle),sin(self.angle)
                        self.link_heading=None
                    return self.transition('square')
                if getattr(self,'return_bend',None):
                    return station.complete_bend(self)
                secondary=station.check_C_entry(self)
                if secondary is not None:return secondary
                if self.needs_fix():
                    self.obs.clear()
                    self.fix_start=self.leg_fixes
                    return self.transition('confirm','acquire fresh vision before blind spur')
                return self.arrived()
            return ZERO
        if self.state=='confirm':
            if (t-self.enter>18. or t-max(self.enter,self.last_exposure or 0.)>6.
                    or abs(v)>.012 or abs(w)>.055):
                return self.replan('junction vision unavailable','vision')
            if self.leg_fixes-self.fix_start>=2 and not self.needs_fix():
                return self.arrived()
            return ZERO
        if self.state=='square':
            # Yaw alone is insufficient evidence of a settled station or
            # finish. Translation resets the quiet interval even at zero yaw.
            if abs(v)>.012 or abs(ds)>.001:
                self.settle=None
                if t-self.enter>3.:
                    return self.stop('translation during final alignment')
                return ZERO
            return self.align(self.errors()[2],w,True)
        rem,cross,e=self.errors()
        if getattr(self,'join_plan',None):
            if not self.leg_fixes:
                if t-self.enter>8.:return self.replan('junction exit tag not confirmed','vision')
                return ZERO
            checked_exit=resume.corridor(self,self.leg)
            if not checked_exit:
                return self.replan('recheck outgoing corridor')
            self.events.append(dict(t=t,leg=self.i+1,state='drive',pose=self.pose,
                       reason='outgoing tag confirmed',tag=self.leg['tag'],fixes=self.leg_fixes))
            self.join_plan=None
            self.progress_time=t
            if checked_exit.get('centre_first'):
                self.retry=dict(source='drive',kind='path',fixes=self.leg_fixes,
                                at=self.path_s,reason='centre after offset turn')
                return resume.point_plan(self)
        unsupported=self.path_s-self.last_support
        supported=self.tail.available(self)
        if supported and not self.leg_fixes and self.leg.get('tag')=='5':
            # Allow one exposure-age window at standstill, then keep looking
            # during motion. Never turn an empty frame into an accepted fix.
            if self.travel<.005 and t-self.enter<.38:return ZERO
            if self.i+1 not in self.tail.used:
                self.tail.used.append(self.i+1)
                self.events.append(dict(t=t,leg=self.i+1,state=self.state,pose=self.pose,
                        reason='Tag 3 anchored odometry',wheel_tail=self.tail.status()))
        if self.view_run and self.leg_fixes:
            self.events.append(dict(t=t,state=self.state,leg=self.i+1,pose=self.pose,
                reason='moving view confirmed',distance_m=self.path_s-self.view_run['at']))
            self.view_run=None
        if self.view_run and not resume.view_clear(self):
            return self.replan('moving view needs confirmation','vision')
        if not supported and not self.view_run and (self.reacquiring or self.pivot_reference and self.leg.get('tag') or self.i>0 and self.leg.get('tag') and (self.exit_pending or self.travel<.005)) and not self.leg_fixes:
            # A stationary set of fresh views before leaving a blind spur.
            missing='station exit tag not confirmed' if self.reacquiring else 'junction exit tag not confirmed'
            return self.replan(missing,'vision') if t-self.enter>8. else ZERO
        # With no inbound camera history, collect the normal three fixes
        # at the first visible exit before driving on a new heading.
        if (self.station_start and self.i==self.station_start['leg']
                and self.leg_fixes<3):
            self.progress_time=t
            self.decision=dict(action='verify station exit',tag=self.leg.get('tag'),fixes=self.leg_fixes)
            return ZERO
        # A pending optional view must not seize the first steering tick.
        # Tag observations already ran above. Only defer optional stops,
        # never defer odometry, contact, unsupported travel or dock checks.
        avoiding=bool(self.rolling_pass or self.escape or self.detour or self.search_sign
                      or any(flags) or max(z[2:4])>66 or max(z[0],z[5])>=58 or max(z[1],z[4])>=38)
        if not avoiding:
            self.refs.guide(self)
        if (self.refresh_at is None and self.leg.get('tag') and self.front_target<.37
                and .48<rem<.80 and unsupported>.58 and self.leg_fixes>=3
                and not self.conflicts and not avoiding
                and abs(e)<.12 and abs(cross)<.035):
            # Collect a new camera baseline before the landmark leaves view.
            self.refresh_at=t
            self.refresh_fixes=self.leg_fixes
            self.obs.clear()
        if self.refresh_at is not None and self.leg_fixes==self.refresh_fixes and avoiding:
            self.refresh_at=None
        if self.refresh_at is not None and self.leg_fixes==self.refresh_fixes:
            if t-self.refresh_at>10.:return self.replan('visual refresh unavailable','vision')
            self.progress_time=t
            return ZERO
        if (not avoiding and not self.approach_checked and self.front_target<.37 and .22<rem<.31
                and self.i+1<len(self.route['legs']) and self.route['legs'][self.i+1].get('dock')
                and abs(e)<.16 and abs(cross)<.035):
            length=self.route['legs'][self.i+1]['length']
            # A/B tags will leave the field of view before the turn. Check
            # the outbound/return uncertainty budget while still visible.
            forecast=self.uncertainty+.015*(rem+2*length)+.004*1.5*pi
            self.approach_checked=True
            if forecast>.058 or unsupported+rem+length>.83:
                self.checking_spur=True
                self.fix_start=self.leg_fixes
                self.spur_time=t
                self.obs.clear()
        if self.checking_spur:
            if t-self.spur_time>15.:return self.replan('approach vision unavailable','vision')
            if self.leg_fixes-self.fix_start<4 or t-self.still<.32 or self.conflicts:
                self.progress_time=t
                return ZERO
            self.checking_spur=False
        if self.return_anchor:
            if not self.return_pivot:
                return self.stop('missing station departure baseline')
            if station.bend(self,v):
                return self.transition('settle','brake for tagged station exit')
        predicted_return=False
        if unsupported>1.15 and not supported:
            # A blind return must retrace the short path just driven into
            # a verified dock. Never reset the time/distance of the last tag.
            if self.return_anchor:
                ok,detail=station.retrace(self)
                if not ok:
                    return station.recover_return(self,detail)
                predicted_return=bool(detail.get('prediction'))
                if predicted_return and 'joint_at' not in self.return_pivot:
                    self.return_pivot['joint_at']=self.last_support
                    self.events.append(dict(t=t,leg=self.i+1,state=self.state,pose=self.pose,
                                     reason='joint wheel prediction verified',retrace=detail))
                if 'isotropic_margin_m' in (detail.get('corridor') or {}):
                    self.return_pivot['projected_return']=True
                if 'straight_budget_m' in detail and not self.return_pivot.get('checked'):
                    self.return_pivot['checked']=True
                    self.events.append(dict(t=t,leg=self.i+1,state=self.state,pose=self.pose,
                                       reason='station return corridor verified',retrace=detail))
            elif self.leg.get('tag') and self.travel<.005 and t-self.enter<=3.:
                # Reacquire while stationary before leaving the junction.
                return ZERO
            else:
                return self.replan('localization unsupported','vision')
        if self.refs.provisional and not self.straight_fix:
            if (self.i or self.travel>.30 or abs(cross)>.035 or abs(e)>.12
                    or self.time-self.start_views[-1][0]>5. or self.uncertainty>.035):
                return self.replan('startup baseline lost support','vision')
            if self.conflicts:
                if t-self.enter>22.:
                    return self.replan('startup conflict unresolved','vision')
                self.progress_time=t
                return ZERO
        if self.straight and not self.straight_fix and self.travel>=.22:
            if not self.check_straight() and self.travel>=.265:
                if self.start_hold is None:
                    self.start_hold=t
                if (t-self.start_hold>15. or t-self.start_views[-1][0]>5. or self.travel>.30):
                    return self.replan('straight start not confirmed','vision')
                return ZERO
            if self.straight_fix and self.start_hold is not None:
                self.progress_time=t
        if self.straight_fix:
            self.start_hold=None
        if self.probe and self.straight_fix:
            return self.transition('probe_done','Tag 3 and wheel check only, no profile written')
        # Corner braking is decided by route pose and momentum only.
        # At an untagged dock entrance, bound the coasting displacement
        # before the blind leg. Tagged exits keep their normal brake point.
        blind_next=(self.i+1<len(self.route['legs']) and self.route['legs'][self.i+1].get('dock'))
        blind_coast=blind_next and abs(e)>.055 and rem<=.005+.145*max(0.,odom[3])
        if (self.state=='drive' and rem<=self.h['dock_tolerance'] and not self.range_guard
                and (abs(e)>.12 or blind_coast)):
            corner=assess(self,[0.]*6,[False]*6,odom[3])
            if corner['action'] in ('pivot','inspect'):
                return self.commit_corner(corner)
        if self.range_guard:
            guard_cmd=self.guard_motion(rem,cross,e,odom[3],w)
            if guard_cmd is not None:
                return guard_cmd
        if self.search_sign:
            transfer=resume.transfer(self,v,w)
            if transfer is not None:return transfer
        if rem<self.best-.009:
            self.progress_time,self.best=t,rem
        if t-self.progress_time>3.4 or t-self.enter>15+self.leg['length']/.028:
            return self.replan('drive stalled','path')
        if rem<-.04 or abs(cross)>.099 or abs(e)>.95:
            return self.replan('outside tracking envelope','path')
        s=self.speed
        limit=self.h['max_v']
        if self.view_run:limit=min(limit,s['visual_check_mps'])
        if predicted_return:limit=min(limit,s['verified_return_mps'])
        pace=s['station_return_mps'] if self.return_anchor else s['survey_approach_mps']
        if self.h.get('survey') and limit>pace:
            # Reserve faster commands for supported, clear straights only.
            approach=.55 if self.leg.get('tag')=='6' else .26
            if (avoiding or self.range_guard or self.conflicts or self.leg_fixes<3
                    or not self.visual_lock or self.uncertainty>.035 or unsupported>.45
                    or abs(cross)>.035 or abs(e)>.10 or abs(w)>.18
                    or 'dock' in self.leg or self.forward_integral<.10 or rem<=approach):
                limit=pace
            else:
                limit=min(limit,pace+.4*(rem-approach),max(pace,v+.008))
        if self.straight and not self.straight_fix and (self.travel>=.22 or self.refs.provisional):
            limit=min(limit,s['visual_check_mps'])
        # A manually placed car has no measured inbound track. Keep the
        # untagged leg at survey approach speed until the first junction.
        if self.station_start and self.i+1==self.station_start['leg']:
            limit=min(limit,s['from_station_mps'])
        if self.cautious or unsupported>.75 or len(self.conflicts)>=2:
            limit=min(limit,s['survey_cruise_mps' if self.h.get('survey') else 'cruise_mps'])
        if self.uncertainty>.05 or rem<.26 or 'dock' in self.leg:
            limit=min(limit,s['near_goal_mps'])
        # The inside edge can disappear between the two left beams before A.
        # Slow before the elbow, including when the live return is weak.
        if self.leg.get('tag')=='6' and rem<.55:
            limit=min(limit,s['tag6_approach_mps'])
        if self.leg.get('dock')=='A':
            limit=min(limit,s['a_entry_mps'])
        if self.uncertainty>.135 and not supported:
            return self.replan('localization uncertain','vision')
        if self.range_guard:
            limit=min(limit,s['range_guard_mps'])
        speed=min(limit,max(s['end_crawl_mps'],1.08*rem))
        # Visually tracked segments historically use the 5 mm trigger.
        # Make that policy explicit. Wheel-only coasting and junction
        # prediction use measured velocity, never a camera position delta.
        brake=.005 if self.visual_lock and not self.range_guard else max(.005,.145*max(v,0.))
        if rem<=brake:
            return self.transition('settle')
        if (not self.rolling_pass and self.side_shift and self.parallel_side and not self.detour
                and not self.range_guard and not self.conflicts and self.leg_fixes>=3
                and rem>.22 and not self.leg.get('dock') and not self.leg.get('finish')
                and not any(flags[2:4]) and max(z[2:4])<=66 and max(powers[2:4])<=66):
            sign=self.parallel_side
            side=5 if sign>0 else 0
            diag=4 if side==5 else 1
            if powers[side]>=490 and flags[side]:
                self.side_peak=(sign,self.travel,t)
            if (self.side_peak and self.side_peak[0]==sign and self.travel-self.side_peak[1]<.12
                    and t-self.side_peak[2]<3. and flags[diag] and not flags[side]
                    and not any(flags[k] for k in (5-side,5-diag)) and abs(e)<.15):
                room=self.field.ray(self.x,self.y,-sign*self.s,sign*self.c)-self.h['radius']-.015
                self.rolling_pass=(sign,self.travel,self.lateral_odom,min(.045,max(0.,room)))
                self.side_peak=None
        if station.zone(self):
            return station.guide(self,speed,w)
        command=self.arbitrate(z,flags,rem,cross,e,speed,w,odom[3])
        if self.mode=='seek_opening' and self.search_sign and not self.corner_plan:
            # Local search could not find a forward arc. Try the planned
            # branch before executing a free-space search in either direction.
            link=dock_link(self)
            if link:
                self.mode='dock_link'
                self.search_sign=0
                self.decision=link
                return self.commit_corner(link)
        if self.h.get('survey') and (self.mode!='track' or abs(command[1])>.18):
            return min(s['avoid_arc_mps'],command[0]),command[1]
        return command

