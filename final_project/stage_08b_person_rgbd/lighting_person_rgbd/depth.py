"""Recover a standing torso landmark from registered depth and a single 2D person box."""
import cv2
import numpy as np
from typing import NamedTuple
from .config import CFG


def depth_metres(msg):
    if msg.encoding not in ('32FC1', '16UC1'):
        raise ValueError('unsupported_depth_encoding')
    code = 'f4' if msg.encoding=='32FC1' else 'u2'
    dtype=np.dtype(('>' if msg.is_bigendian else '<')+code)
    if msg.step < msg.width*dtype.itemsize or len(msg.data)!=msg.height*msg.step:
        raise ValueError('invalid_depth_layout')
    image=np.ndarray((msg.height,msg.width), dtype=dtype, buffer=msg.data, strides=(msg.step,dtype.itemsize))
    return image.astype(np.float32,copy=False) if code=='f4' else image.astype(np.float32)*.001


class Foreground(NamedTuple):
    points: np.ndarray
    u: np.ndarray
    v: np.ndarray
    depth: np.ndarray
    origin: np.ndarray


def foreground(depth, box, k, map_from_optical):
    h,w=depth.shape
    x0,y0,x1,y1=np.asarray(box,dtype=float)
    if not np.isfinite([x0,y0,x1,y1]).all() or x1-x0<12 or y1-y0<32:
        raise ValueError('invalid_person_box')
    x0,y0=max(0,int(x0)),max(0,int(y0))
    x1,y1=min(w,int(np.ceil(x1))),min(h,int(np.ceil(y1)))
    if x1-x0<12 or y1-y0<32 or y0<2 or y1>h-2:
        raise ValueError('body_not_fully_framed')
    if min(k[0],k[4])<=0 or not np.isfinite(k).all():
        raise ValueError('invalid_intrinsics')
    # Subsample the box. The colour camera and the depth camera share one optical origin.
    v,u=np.mgrid[y0:y1:2,x0:x1:2]
    d=depth[v,u]
    good=np.isfinite(d)&(d>=CFG['valid_range_m'][0])&(d<=CFG['valid_range_m'][1])
    z=np.where(good,d,0.)
    optical=np.stack(((u-k[2])*z/k[0],(v-k[5])*z/k[4],z),axis=-1)
    origin=map_from_optical[:3,3]
    cloud=optical@map_from_optical[:3,:3].T+origin
    horizontal=np.linalg.norm(cloud[:,:,:2]-origin[:2],axis=-1)
    core=(u>=x0+.38*(x1-x0))&(u<=x0+.62*(x1-x0))&(v>=y0+.28*(y1-y0))&(v<=y0+.52*(y1-y0))
    core_depth=horizontal[good&core]
    if len(core_depth)<20: raise ValueError('no_torso_depth')
    seed=float(np.median(core_depth))
    mask=good&(np.abs(horizontal-seed)<.30)
    count,labels,_,_=cv2.connectedComponentsWithStats(mask.astype(np.uint8),connectivity=8)
    votes=np.bincount(labels[core&mask],minlength=count)
    if count<2 or np.max(votes[1:])<max(12,.45*len(core_depth)):
        raise ValueError('disconnected_torso')
    index=int(votes[1:].argmax()+1)
    selected=labels==index
    person=cloud[selected]
    if len(person)<150: raise ValueError('insufficient_foreground')
    return Foreground(person,u[selected],v[selected],d[selected],origin)


def torso_landmark(fg):
    person,u,v,d,origin=fg
    # Quantiles reject isolated pixels where the floor touches the feet.
    low,high=np.percentile(person[:,2],[.8,99.2])
    height=high-low
    if not .85<height<2.4: raise ValueError('unsupported_standing_height')
    land_z=low+CFG['height_fraction']*height
    belt=np.abs(person[:,2]-land_z)<.09*height
    if np.count_nonzero(belt)<25: raise ValueError('missing_torso_band')
    surface=np.median(person[belt],axis=0)
    ray=surface[:2]-origin[:2]
    torso_xy=surface[:2]+CFG['torso_surface_offset_m']*ray/max(.01,np.linalg.norm(ray))
    center=np.array([*torso_xy,land_z])
    return center, dict(pixel=[float(np.median(u[belt])),float(np.median(v[belt]))],
        depth_m=float(np.median(d[belt])),standing_height_m=float(height),foreground_samples=int(len(person)),
        surface_map=surface.tolist(), torso_offset_m=CFG['torso_surface_offset_m'])


def locate(depth,box,k,map_from_optical):
    return torso_landmark(foreground(depth,box,k,map_from_optical))
