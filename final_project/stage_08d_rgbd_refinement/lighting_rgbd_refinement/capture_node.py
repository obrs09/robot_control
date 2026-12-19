"""Calibration-only instrumentation of the 8C estimator; no pose truth enters this node."""
from lighting_person_rgbd.localizer import Localizer
from .profiles import observation
from .localizer import spin


class CaptureLocalizer(Localizer):
    def estimate(self,depth,box,k,transform):
        point,details,basis,descriptor=observation(depth,box,k,transform)
        details.update(descriptor=descriptor.tolist(),radial=basis[0].tolist(),
                       origin_xy=transform[:2,3].tolist())
        return point,details


if __name__=='__main__': spin(CaptureLocalizer)
