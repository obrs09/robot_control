"""Match stationary background features between repeated camera poses."""
import cv2
import numpy as np


def features(frames, masks, max_features=2200):
    detector = cv2.SIFT_create(nfeatures=max_features, contrastThreshold=.012)
    result = []
    for image, mask in zip(frames, masks):
        keys, desc = detector.detectAndCompute(image, mask)
        result.append((np.float32([k.pt for k in keys]).reshape(-1,2), desc))
    return result


def frame_pair(first, second):
    p, da = first
    q, db = second
    if min(len(p), len(q)) < 8:
        return None
    matcher = cv2.BFMatcher(cv2.NORM_L2)
    ab = matcher.knnMatch(da, db, k=2)
    ba = matcher.knnMatch(db, da, k=2)
    reverse = {a.queryIdx:a.trainIdx for a,b in ba if a.distance < .85*b.distance}
    good = [a for a,b in ab if a.distance < .85*b.distance and reverse.get(a.trainIdx)==a.queryIdx]
    if len(good) < 8:
        return None
    p = p[[a.queryIdx for a in good]]
    q = q[[a.trainIdx for a in good]]
    transform, keep = cv2.estimateAffine2D(p,q,method=cv2.RANSAC,ransacReprojThreshold=3.,
                                            maxIters=5000, confidence=.995)
    if transform is None:
        return None
    keep = keep.ravel().astype(bool)
    p,q=p[keep],q[keep]
    if len(p)<6 or np.min(np.ptp(p,axis=0))<20:
        return None
    # Scale checks reject an almost collinear affine fit to repeated room texture.
    scales = np.linalg.svd(transform[:,:2],compute_uv=False)
    if scales[1]<.55 or scales[0]>1.65:
        return None
    return p,q,np.median(q-p,axis=0)


def single_view(image, people=(), max_features=900):
    h, w = image.shape
    mask = np.zeros((h, w), np.uint8)
    mask[8:h-8, 8:w-8] = 255
    for person in people:
        x0, y0, x1, y1 = np.rint(person["box"]).astype(int)
        cv2.rectangle(mask, (x0-12, y0-12), (x1+12, y1+12), 0, -1)
    return features([image], [mask], max_features=max_features)[0]


def single_step(first, second, shape, direction=None, threshold=3.0):
    """Match one new exposure against the preceding exposure, in original pixels."""
    result = frame_pair(first, second)
    if result is None:
        return dict(check="insufficient_features", inliers=0)
    points, _, shift = result
    h, w = shape
    span = np.ptp(points, axis=0) / [w, h]
    if len(points)<12 or span[0]<.15 or span[1]<.12:
        return dict(check="insufficient_features", inliers=len(points))
    distance = float(np.linalg.norm(shift))
    if direction is None:
        check = "stationary" if distance<=threshold else "moved_while_held"
    else:
        projected = float(np.dot(shift,direction)/np.linalg.norm(direction))
        if distance<=threshold:
            check="no_visible_travel"
        elif projected>=threshold and projected>=.45*distance:
            check="moving"
        else:
            check="inconsistent_direction"
    return dict(check=check, shift_px=shift.round(2).tolist(), inliers=len(points),
                span_fraction=span.round(2).tolist(), threshold_px=threshold)


def match_groups(first, second):
    pairs=[]
    for i,a in enumerate(first):
        for j,b in enumerate(second):
            result=frame_pair(a,b)
            if result is not None:
                pairs.append((i,j,*result))
    if len(pairs)<3 or min(len({v[k] for v in pairs}) for k in (0,1))<2:
        return dict(status="insufficient_matches",accepted_frame_pairs=len(pairs)),None
    vectors = np.array([v[-1] for v in pairs])
    shift = np.median(vectors,axis=0)
    distance=np.linalg.norm(vectors-shift,axis=1)
    agree = [v for i,v in enumerate(pairs) if distance[i] <= max(8.,.12*np.linalg.norm(shift))]
    if (len(agree)<max(3,.55*len(pairs))
            or min(len({v[k] for v in agree}) for k in (0,1))<2):
        return dict(status="unstable_matches",accepted_frame_pairs=len(pairs)),None
    shift=np.median([v[-1] for v in agree],axis=0)
    best=max(agree,key=lambda v:len(v[2]))
    n=[len(v[2]) for v in agree]
    report=dict(status="matched",background_dx_px=round(float(shift[0]),1),
                background_dy_px=round(float(shift[1]),1),accepted_frame_pairs=len(agree),
                inliers_per_pair=[min(n),max(n)])
    return report,best
