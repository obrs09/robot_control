"""Biased wheel odometry and delayed geometric AprilTag observations for the mobile base."""
from collections import Counter, deque
import math
from pathlib import Path

import numpy as np
import yaml

from lab7_competition.lab5_math import inverse, matrix_from_pose, planar, planar_inverse, xytheta
from lab7_competition.localization import MapOdom
from lab7_competition.course import mobile_camera_file
from lab7_competition.mission import BaseSample
from lab7_competition.navigation import FieldClearance


class TagOdometry:
    def __init__(self, course, drop_tags=False):
        self.loc = MapOdom(course)
        self.scene_tags = {str(k): matrix_from_pose(v) for k,v in course.mobile.get(
            'model_tag_world_poses',course.mobile['tag_world_poses']).items()}
        self.min_image_edge = course.mobile.get('sim_tag_min_edge_px')
        self.field = FieldClearance(course,clearance=0.)
        intrinsics = mobile_camera_file(course, Path(__file__).resolve().parents[1] / 'src/lab7_competition/config')
        camera = yaml.safe_load(intrinsics.read_bytes())
        self.projection = np.array(camera['projection_matrix']['data']).reshape(3,4)
        self.width, self.height = camera['image_width'], camera['image_height']
        half = course.mobile.get('tag_size_m',.136)/2
        self.corners = np.array([[x,y,0.,1.] for x in (-half,half) for y in (-half,half)]).T
        self.drop_tags = drop_tags
        self.start = planar(*course.start)
        self.remaining = deque()
        self.next_image = 0.
        self.raw = np.eye(3)
        self.previous = None
        self.fused = Counter()
        self.moving_fixes = 0
        self.max_raw_xy_error = 0.
        self.max_fused_xy_error = 0.

    def capture(self, now, pose, stamp):
        world_base = np.eye(4)
        world_base[:2,:2] = pose[:2,:2]
        world_base[:2,3] = pose[:2,2]
        world_camera = world_base @ self.loc.camera
        for tag, world_tag in self.scene_tags.items():
            obs = inverse(world_camera) @ world_tag
            camera_corners = obs @ self.corners
            if np.min(camera_corners[2]) < .20:
                continue
            if self.min_image_edge is None and np.max(camera_corners[2]) > 1.60:
                continue
            projected = self.projection @ camera_corners
            u,v = projected[:2]/projected[2]
            if self.min_image_edge is not None:
                outline = np.column_stack((u,v))[[0,1,3,2]]
                if np.min(np.linalg.norm(outline-np.roll(outline,1,axis=0),axis=1)) < self.min_image_edge:
                    continue
            toward_camera = world_camera[:3,3]-world_tag[:3,3]
            # Test visibility up to the printed face. The wall supporting that face is opaque.
            face = world_tag[:2,3] + .001 * world_tag[:2,2]
            # Optical frame: +Z ahead. Only the front face reports a detection.
            if (np.all((u >= 0) & (u < self.width) & (v >= 0) & (v < self.height))
                    and np.dot(world_tag[:3,2],toward_camera)>0
                    and self.field.clear(world_camera[:2,3],face)):
                self.remaining.append((now+.10,stamp,tag,obs))

    def sample(self, now, truth, stationary):
        world = planar(*truth)
        if self.previous is not None:
            dx,dy,da = xytheta(planar_inverse(self.previous) @ world)
            self.raw = self.raw @ planar(1.02*dx,1.02*dy,1.012*da+.003*dx)
        self.previous = world
        stamp = round(now*1e9)
        if not self.drop_tags and now >= self.next_image:
            self.capture(now,world,stamp)
            self.next_image = now+.20
        while self.remaining and self.remaining[0][0] <= now:
            _,captured,tag,obs = self.remaining.popleft()
            self.loc.observe(captured,tag,obs)

        before = self.loc.accepted_stamps.copy()
        pose = self.loc.update(stamp,*xytheta(self.raw))
        for tag,captured in self.loc.accepted_stamps.items():
            if captured != before.get(tag):
                self.fused[tag] += 1
                self.moving_fixes += int(not stationary)
        raw_xy = (self.start @ self.raw)[:2,2]
        self.max_raw_xy_error = max(self.max_raw_xy_error,math.dist(raw_xy,truth[:2]))
        self.max_fused_xy_error = max(self.max_fused_xy_error,math.dist(pose[:2],truth[:2]))
        return BaseSample(pose,stationary,stamp*1e-9,self.loc.tag_stamps_seconds(),np.array(xytheta(self.raw)))

    def stats(self):
        return {'accepted_by_tag':dict(self.fused),'accepted_while_moving':self.moving_fixes,
                'max_uncorrected_xy_error_m':round(self.max_raw_xy_error,5),
                'max_corrected_xy_error_m':round(self.max_fused_xy_error,5)}
