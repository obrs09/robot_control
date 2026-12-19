"""Depth-only torso cross-sections, expressed in a camera-relative horizontal basis."""
import numpy as np
from lighting_person_rgbd.depth import foreground,torso_landmark

# Bands avoid the swinging legs, and include the head and shoulders to resolve oblique views.
BANDS=(.51,.62,.74,.83,.935)


def observation(depth,box,k,map_from_optical):
    fg=foreground(depth,box,k,map_from_optical)
    point,details=torso_landmark(fg)
    xyz=fg.points
    ray=point[:2]-fg.origin[:2]
    radial=ray/np.linalg.norm(ray)
    basis=np.array([radial,[-radial[1],radial[0]]])
    xy=(xyz[:,:2]-point[:2])@basis.T
    height=details['standing_height_m']
    low=np.percentile(xyz[:,2],.8)
    fractions=(xyz[:,2]-low)/height
    features=[]
    for fraction in BANDS:
        band=xy[np.abs(fractions-fraction)<.038]
        if len(band)<30: raise ValueError('insufficient_torso_profile')
        left,right=np.percentile(band[:,1],[5,95])
        width=right-left
        if width<.035: raise ValueError('narrow_torso_profile')
        features.extend([width,(left+right)/2])
        edges=np.linspace(left,right,6)
        for a,b in zip(edges,edges[1:]):
            stripe=band[(band[:,1]>=a)&(band[:,1]<=b),0]
            if len(stripe)<2: raise ValueError('incomplete_torso_profile')
            features.append(float(np.median(stripe)))
    return point,details,basis,np.array(features)/height


class TorsoProfiles:
    def __init__(self,data):
        if data['format']!=1 or tuple(data['bands'])!=BANDS:
            raise ValueError('incompatible_torso_profiles')
        self.descriptors=np.asarray(data['descriptors'],dtype=float)
        self.offsets=np.asarray(data['offset_per_height'],dtype=float)
        self.scale=np.asarray(data['scale'],dtype=float)
        self.limit=float(data['max_profile_distance'])
        if (self.descriptors.ndim!=2 or self.descriptors.shape[1]!=len(BANDS)*7 or
                self.offsets.shape!=(len(self.descriptors),3) or len(self.offsets)<4 or
                self.scale.shape!=(self.descriptors.shape[1],) or not np.all(self.scale>0) or
                not np.isfinite(self.limit) or self.limit<=0 or
                not all(np.isfinite(a).all() for a in (self.descriptors,self.offsets,self.scale))):
            raise ValueError('invalid_torso_profiles')

    def correction(self,descriptor):
        descriptor=np.asarray(descriptor,dtype=float)
        if descriptor.shape!=self.scale.shape or not np.isfinite(descriptor).all():
            raise ValueError('invalid_torso_descriptor')
        residual=(self.descriptors-descriptor)/self.scale
        # Limit the influence of any partially observed clothing or shoulder stripe.
        distances=np.sqrt(np.mean(np.minimum(residual**2,16.),axis=1))
        nearest=np.argsort(distances)[:4]
        if distances[nearest[0]]>self.limit: raise ValueError('unrecognized_torso_profile')
        weights=1./(.035+distances[nearest]**2)**2
        return np.average(self.offsets[nearest],axis=0,weights=weights),float(distances[nearest[0]])

    def estimate(self,depth,box,k,transform):
        point,details,basis,desc=observation(depth,box,k,transform)
        scaled,distance=self.correction(desc)
        offset=scaled*details['standing_height_m']
        point[:2]+=basis.T@offset[:2]
        point[2]+=offset[2]
        details.update(profile_distance=distance,correction_camera_m=offset.tolist(),method='torso_profile')
        return point,details
