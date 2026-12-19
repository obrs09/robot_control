"""Observer-only geometry, orientation bins, frame association and miss intervals."""
import math
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from .config import STAGE, EXPERIMENT


def model_hull():
    scene = ET.parse(STAGE/'assets/gazebo/person_standing/meshes/standing.dae')
    ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
    vertices = []
    for mesh in scene.findall('.//c:library_geometries/c:geometry/c:mesh', ns):
        source = mesh.find('c:vertices/c:input[@semantic="POSITION"]',ns).get('source')[1:]
        floats = mesh.find(f'c:source[@id="{source}"]/c:float_array',ns)
        vertices.append(np.fromstring(floats.text, sep=' ').reshape(-1, 3))
    points = np.concatenate(vertices)
    points = points[ConvexHull(points).vertices]
    visual = ET.parse(STAGE/'worlds/participant.sdf').findtext('.//visual/pose')
    x,y,z,roll,pitch,yaw = map(float,visual.split())
    return Rotation.from_euler('xyz',[roll,pitch,yaw]).apply(points)+[x,y,z]


def projected_box(hull, body, optical, k, width, height):
    world = hull@body[:3,:3].T+body[:3,3]
    camera = (world-optical[:3,3])@optical[:3,:3]
    if np.any(camera[:,2] <= .05):
        raise ValueError('Subject intersects the optical near plane')
    uv = camera[:,:2]/camera[:,2,None]*[k[0],k[4]]+[k[2],k[5]]
    return np.r_[np.clip(uv.min(axis=0),[0,0],[width,height]), np.clip(uv.max(axis=0),[0,0],[width,height])]


def iou(a, b):
    a,b=np.asarray(a),np.asarray(b)
    overlap=np.prod(np.maximum(0,np.minimum(a[2:],b[2:])-np.maximum(a[:2],b[:2])))
    area=np.prod(a[2:]-a[:2])+np.prod(b[2:]-b[:2])-overlap
    return float(overlap/area) if area>0 else 0.


def viewpoint(angle_deg):
    angle=abs((angle_deg+180)%360-180)
    return 'front' if angle<45 else 'side' if angle<135 else 'back'


def hit_for_box(candidates, truth):
    if not candidates: return None, 0., False
    best=max(candidates,key=lambda v:iou(v['box'],truth))
    overlap=iou(best['box'],truth)
    return best,overlap,overlap >= EXPERIMENT['match_iou']


def metrics(rows, period_ns):
    if not rows: raise ValueError('No camera frames')
    intervals=np.diff([r['stamp_ns'] for r in rows])
    if np.any(np.abs(intervals-period_ns)>2_000_000):
        raise ValueError('Camera exposures missing or not monotonic; do not compute a biased detection rate')
    result={}
    for view in ('all','front','side','back'):
        total=hits=0
        run=longest=0
        worst_at=None
        for r in rows:
            if view!='all' and r['view']!=view:
                run=0
                continue
            total+=1
            hits+=int(r['hit'])
            if r['hit']:
                run=0
            else:
                run+=1
                if run>longest:
                    longest=run
                    worst_at=r['stamp_ns']-(run-1)*period_ns
        result[view]=dict(frames=total, hits=hits, rate=hits/total if total else None,
                          longest_miss_frames=longest, longest_miss_s=longest*period_ns/1e9,
                          longest_miss_start_ns=worst_at)
    return result


def signed_sweep(angles):
    arr=np.unwrap(angles)
    return float(math.degrees(arr[-1]-arr[0]))
