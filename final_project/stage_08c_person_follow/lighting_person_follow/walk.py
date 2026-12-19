"""Controlled walking stimuli. Only the fixture and independent evaluator import this module."""
import math
import numpy as np

SPEED=.16
RADIUS=1.
LEAD_S=8.
ARC_S=math.pi*RADIUS/(2*SPEED)
EXIT_S=12.
DURATION={'straight':20.,'turn':LEAD_S+ARC_S+EXIT_S}
CHANNELS=('walk_x','walk_y','left_hip','right_hip')


def path(case,t):
    """Relative ground-plane pose and velocity of the scripted participant."""
    duration=DURATION[case]
    elapsed=min(max(0.,t),duration)
    if case=='straight' or elapsed<LEAD_S:
        x,y,heading,rate=SPEED*elapsed,0.,0.,0.
    else:
        a=min(math.pi/2,(elapsed-LEAD_S)*SPEED/RADIUS)
        x=SPEED*LEAD_S+RADIUS*math.sin(a)
        y=RADIUS*(1-math.cos(a))+SPEED*max(0.,elapsed-LEAD_S-ARC_S)
        heading=a
        rate=SPEED/RADIUS if elapsed<LEAD_S+ARC_S else 0.
    moving=0.<=t<duration
    velocity=np.array([SPEED*math.cos(heading),SPEED*math.sin(heading),rate]) if moving else np.zeros(3)
    return np.array([x,y,heading]),velocity


def leg_angle(case,t):
    fade=min(1.,max(0.,t/.45),max(0.,(DURATION[case]-t)/.45))
    return .16*fade*math.sin(2*math.pi*t/2.8)
