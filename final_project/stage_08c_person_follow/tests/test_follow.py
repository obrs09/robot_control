import math
import unittest
import numpy as np
from lighting_person_follow.control import PersonTrack,drive
from lighting_person_follow.walk import DURATION,LEAD_S,ARC_S,SPEED,path


class FollowControlTests(unittest.TestCase):
    def test_constant_velocity_prediction_filters_range_latency(self):
        track=PersonTrack()
        for i in range(15):
            t=i*.1
            self.assertTrue(track.observe(round(t*1e9),[2.45+.16*t,.08*t,1.05]))
        np.testing.assert_allclose(track.velocity,[.16,.08],atol=1e-3)
        np.testing.assert_allclose(track.at(1_550_000_000),[2.45+.16*1.55,.08*1.55,1.05],atol=1e-3)
        self.assertIsNone(track.at(1_900_000_000))

    def test_no_target_invalid_samples_and_reacquisition(self):
        track=PersonTrack()
        self.assertIsNone(track.at(0))
        for i in range(3): track.observe(i*100_000_000,[2.5,0.,1.])
        self.assertFalse(track.observe(200_000_000,[2.6,0.,1.]))
        self.assertFalse(track.observe(300_000_000,[4.,0.,1.]))
        self.assertFalse(track.observe(300_000_000,[np.nan,0.,1.]))
        self.assertTrue(track.observe(810_000_000,[4.,0.,1.]))
        self.assertIsNone(track.at(810_000_000))
        for t in (910_000_000,1_010_000_000): track.observe(t,[4.,0.,1.])
        np.testing.assert_allclose(track.at(1_010_000_000),[4.,0.,1.])
        np.testing.assert_array_equal(track.velocity,[0.,0.])

    def test_range_and_bearing_control(self):
        self.assertEqual(drive([2.35,0.,1.],[0.,0.],2.35),(0.,0.))
        self.assertAlmostEqual(drive([2.35,0.,1.],[.16,0.],2.35)[0],.16)
        self.assertLess(drive([1.9,0.,1.],[0.,0.],2.35)[0],0)
        self.assertGreater(drive([2.35,.5,1.],[0.,.12],2.35)[1],0)
        self.assertEqual(drive([-2.35,0.,1.],[0.,0.],2.35)[0],0.)

    def test_fixture_is_continuous_through_the_corner(self):
        for t in (LEAD_S,LEAD_S+ARC_S):
            a,v=path('turn',t-1e-5); b,w=path('turn',t+1e-5)
            self.assertLess(np.linalg.norm(a[:2]-b[:2]),.00001)
            np.testing.assert_allclose(v[:2],w[:2],atol=1e-5)
        for case,degrees in [('straight',0),('turn',90)]:
            final,velocity=path(case,DURATION[case]+.2)
            np.testing.assert_array_equal(velocity,np.zeros(3))
            self.assertAlmostEqual(math.degrees(final[2]),degrees)
            self.assertAlmostEqual(np.linalg.norm(path(case,3.)[1][:2]),SPEED)
