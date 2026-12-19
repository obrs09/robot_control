"""Render the two camera images with MuJoCo CPU ray intersections and flat scene colours."""
import math

import mujoco as mj
import numpy as np


class RayCamera:
    def __init__(self, model, height=480, width=640):
        self.model, self.height, self.width = model, height, width
        self.palette = np.vstack([np.uint8(255*model.geom_rgba[:,:3]), [217,217,217]]).astype(np.uint8)
        self.directions = {}

    def update_scene(self, data, camera):
        self.data = data
        self.camera = self.model.camera(camera).id

    def render(self):
        camera = self.camera
        if camera not in self.directions:
            y,x = np.indices((self.height,self.width))
            focal = (self.height/2) / math.tan(math.radians(self.model.cam_fovy[camera])/2)
            rays = np.stack([(x-(self.width-1)/2)/focal, ((self.height-1)/2-y)/focal,
                             -np.ones_like(x)], axis=-1).reshape(-1,3)
            self.directions[camera] = rays/np.linalg.norm(rays,axis=1)[:,None]
        world = np.ascontiguousarray(self.directions[camera] @ self.data.cam_xmat[camera].reshape(3,3).T)
        hit = np.empty(len(world),dtype=np.int32)
        dist = np.empty(len(world))
        mj.mj_multiRay(self.model,self.data,self.data.cam_xpos[camera],world.ravel(),None,True,-1,
                       hit,dist,len(hit),3.)
        return self.palette[hit].reshape(self.height,self.width,3)

    def close(self):
        self.directions.clear()
