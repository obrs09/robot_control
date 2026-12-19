"""Metric A* with footprint inflation, visibility smoothing and differential drive feedback."""
from heapq import heappop, heappush
import math

import numpy as np
from .lab5_math import normalize_angle


class FieldClearance:
    def __init__(self, course, clearance=None):
        r = course.map['clearance_m'] if clearance is None else clearance
        self.bound = course.bounds + [r, r, -r, -r]
        self.obstacles = np.array([w + [-r, -r, r, r] for w in course.walls]).reshape(-1, 4)

    def clear(self, a, b, tracking_margin=0.):
        for p in (a,b):
            if np.any(p < self.bound[:2]-tracking_margin) or np.any(p > self.bound[2:]+tracking_margin):
                return False
        delta = b-a
        for obstacle in self.obstacles:
            box=obstacle+[tracking_margin,tracking_margin,-tracking_margin,-tracking_margin]
            enter, leave = 0., 1.
            for axis in range(2):
                if abs(delta[axis]) < 1e-10:
                    if a[axis] < box[axis] or a[axis] > box[axis+2]:
                        break
                else:
                    t1 = (box[axis]-a[axis])/delta[axis]
                    t2 = (box[axis+2]-a[axis])/delta[axis]
                    enter = max(enter,min(t1,t2))
                    leave = min(leave,max(t1,t2))
                    if enter > leave+1e-9:
                        break
            else:
                return False
        return True


class CircularFieldClearance:
    """Exact swept-disc clearance from a straight centreline to rectangular walls."""
    def __init__(self, course):
        self.radius = course.map['clearance_m']
        self.bounds = course.bounds
        walls = np.asarray(course.walls).reshape(-1,4)
        self.lo, self.hi = walls[:,:2], walls[:,2:]
        self.corners = walls[:,[0,1,0,3,2,1,2,3]].reshape(-1,2)

    def distance(self, a, b):
        # The nearest pair is an endpoint and an edge, a corner and the segment, or an intersection.
        a, b = np.asarray(a), np.asarray(b)
        edge = b-a
        bound = min(np.min(np.minimum(a,b)-self.bounds[:2]),np.min(self.bounds[2:]-np.maximum(a,b)))
        if not len(self.lo):
            return float(bound)
        def endpoint(point):
            gaps = np.maximum(np.maximum(self.lo-point,point-self.hi),0.)
            return np.min(np.sum(gaps*gaps,axis=1))
        dsq = min(endpoint(a),endpoint(b))
        length2 = float(edge@edge)
        if length2 > 1e-15:
            enter, leave = np.zeros(len(self.lo)), np.ones(len(self.lo))
            possible = np.ones(len(self.lo),dtype=bool)
            for axis in range(2):
                if abs(edge[axis]) < 1e-12:
                    possible &= (self.lo[:,axis]<=a[axis]) & (a[axis]<=self.hi[:,axis])
                else:
                    t0,t1 = (self.lo[:,axis]-a[axis])/edge[axis],(self.hi[:,axis]-a[axis])/edge[axis]
                    enter = np.maximum(enter,np.minimum(t0,t1))
                    leave = np.minimum(leave,np.maximum(t0,t1))
            if np.any(possible & (enter<=leave)):
                return min(0.,float(bound))
            offset = self.corners-a
            t = np.clip((offset@edge)/length2,0.,1.)
            gap = offset-t[:,None]*edge
            dsq = min(dsq,np.min(np.sum(gap*gap,axis=1)))
        return min(float(bound),math.sqrt(dsq))

    def clear(self, a, b, tracking_margin=0.):
        return self.distance(a,b) >= self.radius-tracking_margin-1e-10


class FieldPlanner(FieldClearance):
    def __init__(self, course):
        super().__init__(course)
        self.step = course.map['resolution_m']
        self.points = {}
        nx, ny = np.floor((self.bound[2:]-self.bound[:2])/self.step).astype(int)+1
        for i in range(nx):
            for j in range(ny):
                point = self.bound[:2]+self.step*np.array([i,j])
                if self.clear(point, point):
                    self.points[i,j] = point
        self.neighbors = {}
        for (i,j), point in self.points.items():
            edges = []
            for di,dj in [(1,0),(0,1),(-1,0),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]:
                key = i+di,j+dj
                if key in self.points and self.clear(point, self.points[key]):
                    edges.append((key, self.step*math.hypot(di,dj)))
            self.neighbors[i,j] = edges

    def anchor(self, point):
        if not self.clear(point, point):
            raise ValueError(f'Pose {point.round(3)} overlaps an inflated wall or the map boundary')
        for key in sorted(self.points, key=lambda k: np.linalg.norm(self.points[k]-point)):
            if self.clear(point,self.points[key]):
                return key
        raise ValueError(f'No visible grid cell at {point}')

    def plan(self, a, b):
        a, b = np.array(a), np.array(b)
        if self.clear(a,b):
            return [a,b]
        start, goal = self.anchor(a), self.anchor(b)
        parent, cost, queue = {}, {start:0.}, [(0., 0., start)]
        while queue:
            _, g, here = heappop(queue)
            if here == goal:
                break
            if g > cost[here]:
                continue
            for nxt, distance in self.neighbors[here]:
                new = g+distance
                if new < cost.get(nxt,float('inf')):
                    cost[nxt],parent[nxt] = new,here
                    h = np.linalg.norm(self.points[nxt]-self.points[goal])
                    heappush(queue,(new+h,new,nxt))
        else:
            raise ValueError('No route between the two poses on this map')
        chain = [goal]
        while chain[-1] != start:
            chain.append(parent[chain[-1]])
        raw = [a] + [self.points[k] for k in reversed(chain)] + [b]
        path, idx = [a], 0
        while idx < len(raw)-1:
            nxt = len(raw)-1
            while nxt > idx+1 and not self.clear(raw[idx],raw[nxt]):
                nxt -= 1
            path.append(raw[nxt])
            idx = nxt
        return path


def angular_velocity(error, cfg):
    limit = cfg['max_angular_rad_s']
    return float(np.clip(2.4*error,-limit,limit))


def approach_xy(delta, yaw, cfg):
    error = normalize_angle(math.atan2(delta[1],delta[0])-yaw)
    speed = min(cfg['max_linear_m_s'],1.5*float(np.linalg.norm(delta)))
    speed = speed*max(0.,math.cos(error)) if abs(error)<.32 else 0.
    limit = cfg['max_angular_rad_s']
    return speed, float(np.clip(2.8*error,-limit,limit))


class Follower:
    def __init__(self, planner, cfg):
        self.planner, self.cfg = planner,cfg
        self.path = []
        self.index = 0

    def set_goal(self, pose, goal):
        self.goal = goal
        self.path = self.planner.plan(pose[:2],goal[:2])
        self.index = 1

    def velocity(self, pose):
        tol = self.cfg['dock_xy_tol_m']
        # Grid paths can graze the inflated footprint at a corner. Use 1 cm of
        # the tracking reserve for the feedback check as the robot settles.
        if not self.planner.clear(pose[:2], self.path[self.index],.01):
            self.set_goal(pose, self.goal)
        delta = self.path[self.index]-pose[:2]
        distance = float(np.linalg.norm(delta))
        final = self.index == len(self.path)-1
        if not final and distance < max(.028, tol) and self.planner.clear(pose[:2],self.path[self.index+1],.01):
            self.index += 1
            return 0.,0.,False
        if final and distance <= tol:
            error = normalize_angle(self.goal[2]-pose[2])
            if abs(error) <= math.radians(self.cfg['dock_yaw_tol_deg']):
                return 0.,0.,True
            return 0.,angular_velocity(error,self.cfg),False
        v,w = approach_xy(delta,pose[2],self.cfg)
        return v,w,False
