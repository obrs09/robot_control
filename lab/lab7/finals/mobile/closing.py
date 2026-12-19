"""One steering owner for a closing side wall in a straight corridor.
Light trends are used for avoidance only. Displacement is measured in the
odometry frame frozen on entry, independent of later visual pose updates.
"""
from collections import deque
from math import atan2, cos, sin, pi
from statistics import median
from field import wrap, clamp


class ClosingWall:
    def __init__(self):
        self.samples=deque(maxlen=100)
        self.arc=None
        self.last_stamp=None
        self.bend=None
        self.departure=None
        self.departure_held=0.

    def clear(self):
        self.samples.clear()
        self.arc=None
        self.bend=None
        self.departure=None
        self.departure_held=0.

    def approach(self,n,z,flags,rem,cross,e,speed,rate):
        """Hand a side avoidance over to the incoming leg of a tagged elbow.
        The existing brake point, pivot, exit fix and route bounds still apply.
        """
        if (n.i+1>=len(n.route['legs']) or n.range_guard or n.conflicts or n.detour
                or n.search_sign or n.rolling_pass or n.leg_fixes<3 or not n.visual_lock
                or n.uncertainty>.042 or n.path_s-n.last_support>.65 or not n.leg.get('tag')
                or n.front_target>=.37 or n.travel<2*n.h['radius'] or rem<=0):
            return
        nxt=n.route['legs'][n.i+1]
        turn=wrap(nxt['angle']-n.angle)
        if not nxt.get('tag') or abs(abs(turn)-pi/2)>1.e-6:return
        sign=1 if turn>0 else -1
        side,diag=(5,4) if sign>0 else (0,1)
        inside,inside_diag=5-side,5-diag
        # A frontal obstacle, opposing return or projecting corner takes
        # priority over this side-only handoff, even within a latched bend.
        if (any(flags[j] for j in (2,3,inside,inside_diag,diag)) or max(z[2:4])>66
                or z[inside]>=58 or z[inside_diag]>21 or z[diag]>=38):
            return
        if self.bend is None:
            continuing=self.arc is not None and self.arc[0]==sign
            pressure=flags[side] or z[side]>=58 or n.escape==sign
            if not continuing and not (pressure and sign*cross>.035):return
            self.bend=sign
        # Compute the most restrictive safe lateral displacement along the
        # incoming segment. A receding inside edge is not extra clearance
        # for a turn that has not been reached yet.
        radius=n.h['radius']
        steps=int(rem/.01)+1
        reserve=radius+.018+n.uncertainty
        room=min(n.field.ray(n.x+n.c*rem*k/steps,n.y+n.s*rem*k/steps,
                             -sign*n.s,sign*n.c) for k in range(steps+1))-reserve
        left=0.
        if self.arc:
            _,_,_,u,v,b,_,_=self.arc
            x,y,_=n.prev
            left=max(0.,.020-sign*((y-v)*cos(b)-(x-u)*sin(b)))
        lateral=min(left,max(0.,room))
        # Do not spend a new lateral budget every time the flag reappears.
        # If the other side is clear after the response, track the original
        # line gradually. Never turn toward an active outer-wall warning.
        outer=flags[side] or z[side]>=58 or z[diag]>21
        if not outer:
            lateral=min(lateral,-sign*cross)
        target=sign*clamp(atan2(lateral,max(rem,radius)),.12)
        coast=wrap(e+.20*rate*n.turn_scale)
        omega=clamp(2.45*wrap(target-coast),min(n.speed['avoid_radps'],n.h['max_w']))
        n.side_peak=n.side_shift=None
        n.parallel_side=n.escape=0
        n.mode='bend_approach'
        n.decision=dict(action='bend_approach',side=sign,remaining_m=rem,
                        requested_shift_m=left,available_m=room,lateral_m=lateral,
                        target_rad=target,coast_rad=coast,next_tag=nxt['tag'])
        return min(speed,n.speed['avoid_arc_mps']),omega

    def drive(self,n,z,flags,rem,cross,e,speed,rate):
        radius=n.h['radius']
        if not getattr(self,'departure',None) and n.prev is not None and rem<=2*radius:
            cmd=self.approach(n,z,flags,rem,cross,e,speed,rate)
            if cmd is not None:return cmd
        active=getattr(self,'departure',None)
        if (n.prev is None or n.detour or n.search_sign or n.range_guard or n.conflicts
                or not n.leg.get('tag') or n.leg.get('finish') or n.leg_fixes<3
                or n.travel<2*radius or (not active and (rem<2*radius or n.approach_window(rem)))
                or any(flags[2:4]) or max(z[2:4])>66):
            self.clear()
            return
        # Compare a channel only with its own earlier returns. Cross-channel
        # ratios cannot measure separation or distinguish a dark opposite wall.
        power=[v*g for v,g in zip(z,n.ratios)]
        if self.last_stamp!=n.ir_stamp:
            self.last_stamp=n.ir_stamp
            self.samples.append((n.travel,power))
        x,y,yaw=n.prev
        if self.arc is None:
            if abs(e)>.12 or not n.continuous_lane():return
            for sign,side,diag in ((1,5,4),(-1,0,1)):
                if sign*cross<=0 or power[side]<58:continue
                bands=[[],[],[]]
                for s,values in reversed(self.samples):
                    j=int((n.travel-s)*3/(2*radius))
                    if j>=3:break
                    bands[j].append(values[side])
                if min(map(len,bands))<3:continue
                now,mid,before=map(median,bands)
                # Require sustained growth over distance, not a single peak.
                if not (now>mid>before and now-before>=58 and now>=2*before):continue
                if abs(rate)>.055:continue
                self.arc=(sign,side,diag,x,y,yaw,n.travel,now)
                break
        if not self.arc:return
        sign,side,diag,u,v,b,start,peak=self.arc
        other,other_diag=5-side,5-diag
        if (flags[other] or flags[other_diag] or z[other]>=58 or z[other_diag]>21
                or power[other]>=58 or (not active and rem<=2*radius)):
            self.clear()
            return
        advance=n.travel-start
        away=sign*((y-v)*cos(b)-(x-u)*sin(b))
        active=getattr(self,'departure',None)
        if not active and (advance>=2*radius or (advance>=radius and power[side]<=peak/2)):
            self.clear()
            return
        # Keep the original 20 mm lateral manoeuvre and map reserve. Use the
        # displacement since closure was observed, not the route cross-track
        # error accumulated since the start of this leg.
        room=min(n.field.ray(n.x+t*n.c,n.y+t*n.s,-sign*n.s,sign*n.c)
                 for t in (0.,radius))-radius-.012
        # If optical pressure is confirmed and the wheels show no lateral
        # response, do not command parallel travel into the same side.
        # Opposed range sums describe corridor WIDTH independently of the
        # estimated lateral position. The origin of this motion is wheel-only.
        if (not active and flags[side] and not any(flags[j] for j in (other,other_diag,2,3))
                and advance>=radius/2 and away<=.002 and room<=.002
                and n.continuous_lane() and not n.leg.get('dock')
                and not n.rolling_pass and not n.approach_window(rem)):
            widths=[sum(n.field.ray(n.x+t*n.c,n.y+t*n.s,-s*n.s,s*n.c)
                        for s in (-1,1)) for t in (0.,radius,2*radius)]
            if min(widths)-2*radius>=2*(.020+.018+n.uncertainty):
                # Freeze the measured wheel heading corresponding to the route axis.
                # A later optical pose update must not undo this manoeuvre.
                self.departure=active=(x,y,yaw-e/n.turn_scale,n.travel,max(.002,min(.020,(room+.012)/2)))
        if active:
            u0,v0,b,origin,budget=active
            progress=n.travel-origin
            shifted=sign*((y-v0)*cos(b)-(x-u0)*sin(b))
            # Keep one parallel offset until the planned turn. If the side
            # clears, spend only half the opposite wall's estimated physical
            # gap. Hard evidence can call for the full bounded shift.
            if flags[side]:self.departure_held=max(self.departure_held,min(.020,shifted))
            goal=.020 if flags[side] else max(budget,self.departure_held)
            remaining=goal-shifted
            # While contact pressure is quiet, do not recenter on the old
            # global line. Hold the local line through the intersection.
            if rem<=0.:
                self.clear()
                return
        else:
            remaining=max(0.,min(.020-away,room))
        target=sign*clamp(atan2(remaining,radius/2),.20)
        # Respect both the initial wheel axis and the current route sector.
        delta=wrap(yaw-b)*n.turn_scale
        turn=sign*min(sign*(target-delta),.20-sign*e)
        omega=clamp(2.45*(turn-.20*rate*n.turn_scale),min(n.speed['avoid_radps'],n.h['max_w']))
        n.side_peak=n.side_shift=n.rolling_pass=None
        n.parallel_side=n.escape=0
        n.mode='escape_left' if sign>0 else 'escape_right'
        n.decision=dict(action='closing_wall',side=sign,advance_m=advance,away_m=away,
                        entry_power=peak,remaining_m=remaining,room_m=room,
                        relative_yaw=delta,target_rad=target)
        if active:
            n.decision.update(action='wheel_side_departure',shifted_m=shifted,progress_m=progress,
                              target_shift_m=goal)
            aligned=abs(remaining)<=.003 and abs(delta)<.045 and not flags[diag]
            return min(speed,n.speed['avoid_arc_mps' if aligned else 'tight_arc_mps']),omega
        return min(speed,n.speed['oblique_mps' if flags[diag] else 'avoid_arc_mps']),omega

