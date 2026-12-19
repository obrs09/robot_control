"""Lab 6 calibrated stereo geometry and multi-object table matching."""
import numpy as np


def plane_xy(ray, camera_from_base, z):
    rotation = camera_from_base[:3,:3].T
    origin = -rotation @ camera_from_base[:3,3]
    direction = rotation @ np.r_[ray, 1.]
    if abs(direction[2]) < 1e-8:
        return np.full(2,np.inf)
    return (origin + direction*(z-origin[2])/direction[2])[:2]


def table_matches(left_image, right_image, cameras, station):
    """Return one-to-one, unambiguous observations in arm base coordinates."""
    # The base receives 3-D points. Only the camera PCs need the stereo libraries.
    from scipy.optimize import linear_sum_assignment
    from lab6_vision.components import component_candidates
    from lab6_vision.geometry import manual_world_xyz, rectified_reprojection_error, undistort_to_normalized
    region = np.asarray(station['pick_region_m'])
    height = station['table_z_m']+station['cube_height_m']
    tolerance = station['stereo_height_tolerance_m']
    candidates = []
    for image, (K,D,R,P,H) in zip((left_image,right_image),cameras):
        side = []
        components, _, _ = component_candidates(image, station['dark_threshold'], reject_holes=True)
        for component in components:
            uv = component.center
            ray = undistort_to_normalized(uv,K,D,R)
            point = plane_xy(ray,H,height)
            if np.all(point>=region[:2]-.04) and np.all(point<=region[2:]+.04):
                side.append((uv,ray,component.aspect))
        candidates.append(side)
    left,right = candidates
    if not left or not right or len(left)*len(right)>256:
        return []
    costs = np.full((len(left),len(right)),1.e5)
    valid = {}
    for i,(uvl,rayl,rl) in enumerate(left):
        for j,(uvr,rayr,rr) in enumerate(right):
            if not .55 <= rl/rr <= 1.82:
                continue
            xyz = manual_world_xyz(rayl,rayr,cameras[0][4],cameras[1][4])
            if xyz is None or abs(xyz[2]-height)>tolerance:
                continue
            if np.any(xyz[:2]<region[:2]) or np.any(xyz[:2]>region[2:]):
                continue
            err = [rectified_reprojection_error(xyz,uv,*model) for uv,model in zip((uvl,uvr),cameras)]
            if max(err)>station['max_reprojection_px'] or not np.isfinite(err).all():
                continue
            costs[i,j] = sum(err)/station['max_reprojection_px']+abs(xyz[2]-height)/tolerance
            valid[i,j] = (xyz,uvl,uvr,err)
    output = []
    rows,cols = linear_sum_assignment(costs)
    for i,j in zip(rows,cols):
        if (i,j) not in valid:
            continue
        alternatives = [*np.delete(costs[i,:],j),*np.delete(costs[:,j],i)]
        if alternatives and min(alternatives) < costs[i,j]+.15:
            continue
        output.append(valid[i,j])
    return sorted(output,key=lambda item:(item[0][0],item[0][1]))


def table_observations(left_image,right_image,cameras,station):
    return [match[0] for match in table_matches(left_image,right_image,cameras,station)]


def stable_target(frames, excluded, after):
    """Fresh independent frames of the same physical item, even if their order changes."""
    valid = [(stamp,pts) for stamp,pts in frames if stamp >= after]
    if len(valid)<3:
        return None
    last = valid[-3:]
    if last[-1][0]-last[0][0] > 2.0 or not last[0][0]<last[1][0]<last[2][0]:
        return None
    for candidate in last[-1][1]:
        if any(np.linalg.norm(candidate[:2]-prev[:2]) < .022 for prev in excluded):
            continue
        matched = [candidate]
        for _,points in last[:-1]:
            if points:
                nearest = min(points,key=lambda p:np.linalg.norm(p-candidate))
                if np.linalg.norm(nearest-candidate) <= .012:
                    matched.append(nearest)
        if len(matched)==3:
            return np.median(matched,axis=0)
    return None


def source_cleared(st, frames, source, after):
    """Look only at the original table position after release and retreat."""
    if st['target_mode']=='taught':
        return True
    recent = [(t,pts) for t,pts in frames if t>=after][-3:]
    if len(recent)!=3 or not recent[0][0]<recent[1][0]<recent[2][0] or recent[-1][0]-recent[0][0]>2.:
        return False
    return all(all(np.linalg.norm(pt[:2]-source[:2]) > .022 for pt in pts) for _,pts in recent)


def station_target(st, frames, excluded, after):
    if st['target_mode']=='taught':
        return np.array(st['slots_m'][len(excluded)])
    return stable_target(frames,excluded,after)
