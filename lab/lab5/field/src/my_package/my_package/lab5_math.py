"""Small, ROS-independent homogeneous-transform helpers for Lab 5.

Frames use ^A T_B = pose of frame B expressed in frame A.
Quaternion order is always xyzw.
"""
import math
import numpy as np


def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(q):
    x, y, z, w = [float(v) for v in q]
    n = math.sqrt(x*x + y*y + z*z + w*w)
    if n < 1e-12:
        raise ValueError('Zero quaternion')
    x, y, z, w = (v/n for v in (x,y,z,w))
    return math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))


def matrix_from_pose(p):
    """[x,y,z,qx,qy,qz,qw] -> 4x4 rigid transformation."""
    if len(p) != 7:
        raise ValueError('Expected pose [x,y,z,qx,qy,qz,qw]')
    t = np.array(p[:3], dtype=float)
    x,y,z,w = (float(v) for v in p[3:])
    qnorm = math.sqrt(x*x+y*y+z*z+w*w)
    if qnorm < 1e-12 or not np.all(np.isfinite(p)):
        raise ValueError('Invalid quaternion or non-finite pose')
    x,y,z,w = (v/qnorm for v in (x,y,z,w))
    rot = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ], dtype=float)
    T = np.eye(4)
    T[:3,:3] = rot
    T[:3,3] = t
    return T


def inverse(T):
    U = np.eye(4)
    U[:3,:3] = T[:3,:3].T
    U[:3,3] = -U[:3,:3] @ T[:3,3]
    return U


def quaternion_from_matrix(m):
    """Rotation matrix -> unit quaternion xyzw (with stable branch handling)."""
    m = np.asarray(m, dtype=float)
    tr = float(np.trace(m))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25*s
        x = (m[2,1]-m[1,2])/s
        y = (m[0,2]-m[2,0])/s
        z = (m[1,0]-m[0,1])/s
    elif m[0,0] > m[1,1] and m[0,0] > m[2,2]:
        s = math.sqrt(max(0.0,1+m[0,0]-m[1,1]-m[2,2]))*2
        x=0.25*s; y=(m[0,1]+m[1,0])/s; z=(m[0,2]+m[2,0])/s; w=(m[2,1]-m[1,2])/s
    elif m[1,1] > m[2,2]:
        s = math.sqrt(max(0.0,1+m[1,1]-m[0,0]-m[2,2]))*2
        y=0.25*s; x=(m[0,1]+m[1,0])/s; z=(m[1,2]+m[2,1])/s; w=(m[0,2]-m[2,0])/s
    else:
        s = math.sqrt(max(0.0,1+m[2,2]-m[0,0]-m[1,1]))*2
        z=0.25*s; x=(m[0,2]+m[2,0])/s; y=(m[1,2]+m[2,1])/s; w=(m[1,0]-m[0,1])/s
    q = np.array([x,y,z,w],dtype=float)
    return q/np.linalg.norm(q)


def planar(x,y,yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s,x],[s,c,y],[0,0,1]],float)


def planar_inverse(T):
    U=np.eye(3)
    U[:2,:2]=T[:2,:2].T
    U[:2,2]=-U[:2,:2]@T[:2,2]
    return U


def xytheta(T):
    return (float(T[0,2]),float(T[1,2]),math.atan2(T[1,0],T[0,0]))


def world_robot_from_tag(world_tag, camera_tag, robot_camera):
    """^O T_R = ^O T_M @ inv(^C T_M) @ inv(^R T_C)."""
    return world_tag @ inverse(camera_tag) @ inverse(robot_camera)
