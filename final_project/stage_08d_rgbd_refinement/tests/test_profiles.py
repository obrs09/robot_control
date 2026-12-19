import json
import unittest
import numpy as np
from lighting_rgbd_refinement.config import PROFILE_FILE
from lighting_rgbd_refinement.profiles import BANDS,TorsoProfiles,observation


class ProfileTests(unittest.TestCase):
    def test_geometry_is_invariant_to_map_origin_and_heading(self):
        intrinsics=np.array([400.,0.,319.5,0.,400.,239.5,0.,0.,1.])
        image=np.full((480,640),5.5,np.float32)
        image[145:425,280:360]=2.5
        box=[269,137,371,431]
        tf=np.array([[0.,0.,1.,1.],[-1.,0.,0.,2.],[0.,-1.,0.,1.],[0.,0.,0.,1.]])
        yawed=np.array([[0.,-1.,0.,1.],[1.,0.,0.,-2.],[0.,0.,1.,.35],[0.,0.,0.,1.]])
        point,_,_,f=observation(image,box,intrinsics,tf)
        moved,_,_,other=observation(image,box,intrinsics,yawed@tf)
        self.assertEqual(f.shape,(7*len(BANDS),))
        np.testing.assert_allclose(f,other,atol=1e-6)
        np.testing.assert_allclose(moved,(yawed@[*point,1.])[:3],atol=1e-6)
        # A nonzero horizontal and vertical correction must rotate with the camera too.
        synthetic=dict(format=1,bands=BANDS,descriptors=[f.tolist()]*4,offset_per_height=[[.02,-.04,.03]]*4,
                       scale=np.ones_like(f).tolist(),max_profile_distance=1.)
        matcher=TorsoProfiles(synthetic)
        ref,_=matcher.estimate(image,box,intrinsics,tf)
        after,_=matcher.estimate(image,box,intrinsics,yawed@tf)
        np.testing.assert_allclose(after,(yawed@[*ref,1.])[:3],atol=1e-6)
        self.assertGreater(np.linalg.norm(ref-point),.05)

    def test_published_profile_and_unrecognized_measurements(self):
        matcher=TorsoProfiles(json.loads(PROFILE_FILE.read_text()))
        v,d=matcher.correction(matcher.descriptors[12])
        self.assertEqual(d,0.)
        self.assertTrue(np.isfinite(v).all())
        with self.assertRaisesRegex(ValueError,'unrecognized'):
            matcher.correction(np.ones_like(matcher.scale)*70.)
        with self.assertRaisesRegex(ValueError,'invalid_torso_descriptor'):
            matcher.correction(np.ones_like(matcher.scale)*np.nan)

    def test_calibration_schema(self):
        raw=json.loads(PROFILE_FILE.read_text())
        self.assertEqual(len(raw['descriptors']),36)
        self.assertGreater(raw['training_frames'],160)
        raw['scale']=[0.]*len(raw['scale'])
        with self.assertRaisesRegex(ValueError,'invalid_torso_profiles'): TorsoProfiles(raw)
