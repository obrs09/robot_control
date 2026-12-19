"""Offline longitudinal checks from metre sticks. Image pixels use the native JPEG axes."""
import json
from field import ROOT

def metres(a,b,x,k):
    # Fit per-stick perspective using the periodic 1 cm tick marks.
    t=(x-a)/(b-a)
    return t/(1+k*(1-t))

def measurements():
    # Points are floor contacts projected onto the edge of the ruler.
    green=1-metres(0,674,216,.160)+metres(675,1206,930,.115)
    opening=1-metres(675,1206,930,.115)
    b_span=1-metres(426,1084,250,-.075)
    # Intersect the two visible sides parallel to the B approach
    # (197,162)-(562,251) and (0,1125)-(479,1083). Their vanishing point
    # is (3050,858). From the inner corner (181,519) the corresponding
    # ray crosses the ruler at y=561. Less certain than direct readings.
    b_neck=1-metres(426,1084,561,-.075)
    c_near=1+metres(719,1194,758,.140)
    c_far=1+metres(719,1194,1090,.140)
    return dict(green_run=green,b_width=opening,b_span=b_span,b_neck=b_neck,
        c_near=c_near,c_far=c_far,c_opening=c_far-c_near,
        c_near_other=metres(248,517,546,-.25),
        c_depth=1-metres(352,877,545,.295))

if __name__=='__main__':
    m=measurements()
    print(m)
    (ROOT/'reports/photo_dimensions412.json').write_text(json.dumps(m,indent=2))
