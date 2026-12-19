"""Planar rigid transforms and robust scan-to-survey registration."""
import math
import numpy as np
from lighting_orbit_control.polar import wrap


def rotation(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s],[s,c]])


def compose(a,b):
    return np.r_[a[:2]+rotation(a[2])@b[:2],wrap(a[2]+b[2])]


def inverse(p):
    return np.r_[-rotation(-p[2])@p[:2],-p[2]]


def fit_walls(points,initial,x_faces,y_faces):
    """Reject clutter, poorly constrained scans, and implausible pose changes."""
    pose=initial.copy()
    for _ in range(4):
        rel=points@rotation(pose[2]).T
        world=rel+pose[:2]
        residuals=np.column_stack([world[:,0]-x_faces[0],world[:,0]-x_faces[1],
                                   world[:,1]-y_faces[0],world[:,1]-y_faces[1]])
        face=np.argmin(abs(residuals),axis=1)
        residual=residuals[np.arange(len(points)),face]
        keep=abs(residual)<.28
        xwall=face[keep]<2
        if min(xwall.sum(),(~xwall).sum())<12: raise ValueError('insufficient_wall_geometry')
        jac=np.column_stack([xwall,~xwall,np.where(xwall,-rel[keep,1],rel[keep,0])])
        residual=residual[keep]
        weight=np.sqrt(np.minimum(1.,.025/np.maximum(np.abs(residual),1e-9)))
        step,_,rank,_=np.linalg.lstsq(jac*weight[:,None],-residual*weight,rcond=None)
        if rank!=3: raise ValueError('ambiguous_wall_geometry')
        pose+=step
        if np.max(abs(step))<1e-5: break
    if np.linalg.norm(pose[:2]-initial[:2])>.25 or abs(wrap(pose[2]-initial[2]))>.12:
        raise ValueError('localization_jump')
    rms=float(np.sqrt(np.mean(residual**2)))
    if rms>.08: raise ValueError('wall_fit_residual')
    return pose,int(len(residual)),rms
