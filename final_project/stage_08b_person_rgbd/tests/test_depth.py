from types import SimpleNamespace
import unittest
import numpy as np
from lighting_person_rgbd.config import CFG
from lighting_person_rgbd.depth import depth_metres, locate


class DepthTests(unittest.TestCase):
    def setUp(self):
        self.k=np.array([400.,0.,319.5,0.,400.,239.5,0.,0.,1.])
        self.tf=np.array([[0.,0.,1.,1.],[-1.,0.,0.,2.],[0.,-1.,0.,1.],[0.,0.,0.,1.]])
        self.box=[269,137,371,431]
        self.image=np.full((480,640),5.5,np.float32)
        self.image[145:425,280:360]=2.50
        self.image[210:218,310:320]=np.nan

    def test_body_depth_rejects_background_and_backprojects_in_map(self):
        point,details=locate(self.image,self.box,self.k,self.tf)
        self.assertAlmostEqual(details['depth_m'],2.50,places=4)
        np.testing.assert_allclose(point[:2],[3.50+CFG['torso_surface_offset_m'],2.],atol=.016)
        low=1.-(424.-239.5)*2.5/400
        high=1.-(145.-239.5)*2.5/400
        self.assertAlmostEqual(point[2],low+CFG['height_fraction']*(high-low),delta=.035)
        self.assertGreater(details['foreground_samples'],2000)
        # A yawed and translated camera must return the corresponding rotated map point.
        yawed=np.array([[0.,-1.,0.,1.],[1.,0.,0.,-2.],[0.,0.,1.,.3],[0.,0.,0.,1.]])
        other,_=locate(self.image,self.box,self.k,yawed@self.tf)
        np.testing.assert_allclose(other,(yawed@[*point,1.])[:3],atol=1e-6)

    def test_layout_and_units(self):
        for encoding,code,mult in [('32FC1','f4',1.),('16UC1','u2',1000.)]:
            raw=np.array([[1*mult,2*mult,3*mult,99],[4*mult,5*mult,6*mult,99]],dtype='>'+code)
            msg=SimpleNamespace(encoding=encoding,width=3,height=2,step=raw.strides[0],
                                data=raw.tobytes(),is_bigendian=True)
            np.testing.assert_allclose(depth_metres(msg),[[1,2,3],[4,5,6]])
            msg.data=msg.data[:-1]
            with self.assertRaisesRegex(ValueError,'layout'): depth_metres(msg)

    def test_missing_range_and_truncated_body(self):
        with self.assertRaisesRegex(ValueError,'no_torso_depth'):
            locate(np.full_like(self.image,np.inf),self.box,self.k,self.tf)
        with self.assertRaisesRegex(ValueError,'body_not_fully_framed'):
            locate(self.image,[270,1,377,431],self.k,self.tf)
        with self.assertRaisesRegex(ValueError,'body_not_fully_framed'):
            locate(self.image,[270,137,377,480],self.k,self.tf)


if __name__=='__main__':
    unittest.main()
