"""Splice a new rate-limited trajectory at the reference reached by the previous one."""
import numpy as np
from lighting_mast_manager.limits import limited_step


class CameraTrajectory:
    def __init__(self, speeds, bounds, horizon):
        self.speeds = np.array(speeds)
        self.bounds = np.asarray(bounds).T
        self.horizon = horizon
        self.previous = None

    def segment(self, now, measured, goal):
        start = np.asarray(measured)
        if self.previous is not None:
            last_at, previous_start, previous_end = self.previous
            fraction = np.clip((now-last_at)/self.horizon, 0., 1.)
            interpolated = previous_start + fraction*(previous_end-previous_start)
            # Limit the command lead over actual encoders if a joint stalls.
            start = np.clip(interpolated, start-.25*self.speeds, start+.25*self.speeds)
        start = np.clip(start, *self.bounds)
        end = np.asarray(limited_step(start, goal, self.speeds, self.horizon))
        self.previous = (now, start, end)
        return start, end
