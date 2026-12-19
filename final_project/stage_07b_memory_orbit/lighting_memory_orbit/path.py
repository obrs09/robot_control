"""Circle traversal measured from successive positions, including the ±pi crossing."""
import math
import numpy as np
from lighting_orbit_control.polar import wrap,clip,radial_entry,circle_command,brake_speed


def reference_in_base(center,pose):
    dx,dy=center[:2]-pose[:2]
    c,s=math.cos(pose[2]),math.sin(pose[2])
    return np.array([c*dx+s*dy,-s*dx+c*dy,center[2]])


def stable_center(samples):
    points=np.asarray(samples,float)
    if len(points)<5 or not np.all(np.isfinite(points)): return None
    result=np.median(points,axis=0)
    if max(np.linalg.norm(points-result,axis=1))>.055: return None
    return result


def correction(old,fresh):
    candidate=stable_center(fresh)
    if candidate is None: raise ValueError('inconsistent_return_observations')
    if np.linalg.norm(candidate-old)>.30: raise ValueError('return_observation_outside_gate')
    return candidate


class Lap:
    def __init__(self,radius,speed,direction):
        if not (1.5<=radius<=3.0 and .06<=speed<=.20 and direction in (-1,1)):
            raise ValueError('Radius 1.5–3.0 m, speed 0.06–0.20 m/s, direction ±1 required')
        self.radius,self.speed,self.direction=radius,speed,direction
        self.phase='entry'; self.progress=0.; self.previous=None; self.start=None

    def step(self,center,pose):
        x,y,_=reference_in_base(center,pose)
        radius=math.hypot(x,y)
        if not .9<radius<4.5: raise ValueError('target_distance_outside_workspace')
        theta=math.atan2(pose[1]-center[1],pose[0]-center[0])
        if self.phase=='entry':
            cmd=radial_entry(x,y,self.radius)
            if abs(radius-self.radius)<.035: self.phase='align'; return 0.,0.
            return cmd.linear,cmd.angular
        if self.phase=='align':
            cmd=circle_command(x,y,self.radius,self.speed,self.direction,align=True)
            if abs(cmd.bearing_error)<.035:
                self.phase='orbit'; self.previous=theta; self.start=pose[:2].copy()
            return 0.,cmd.angular
        if self.phase=='orbit':
            delta=wrap(theta-self.previous)
            if abs(delta)>.15 or abs(radius-self.radius)>.40: raise ValueError('orbit_localization_discontinuity')
            self.progress+=self.direction*delta; self.previous=theta
            if self.progress<-.04: raise ValueError('wrong_orbit_direction')
            remain=math.tau-self.progress
            if remain<=.001:
                if np.linalg.norm(pose[:2]-self.start)>.15: raise ValueError('loop_did_not_close')
                self.phase='face'; return 0.,0.
            speed=brake_speed(self.speed,remain,self.radius)
            cmd=circle_command(x,y,self.radius,speed,self.direction)
            return cmd.linear,cmd.angular
        if self.phase=='face':
            beta=math.atan2(y,x)
            if abs(beta)<.025: self.phase='reacquire'; return 0.,0.
            return 0.,clip(1.1*beta,-.25,.25)
        return 0.,0.
