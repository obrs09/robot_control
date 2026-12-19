import math
import unittest

import numpy as np

from my_package.lab5_math import matrix_from_pose, planar, xytheta
from my_package.lab5_tag_navigation import OdomHistory, TAG_IDS, TagNavigation


class TestTagTurn(unittest.TestCase):
    def test_capture_time_and_heading_wrap(self):
        h=OdomHistory()
        t=1_000_000_000
        h.add(t, 2.,-1.,math.radians(179))
        h.add(t+100_000_000, 2.,-1.,math.radians(-179))
        self.assertAlmostEqual(math.degrees(xytheta(h.at(t+50_000_000))[2]),1.)
        self.assertIsNone(h.at(t-1))
        self.assertIsNone(h.at(t+110_000_000))

    def test_map_first_then_correct_and_reject_jump(self):
        nav=TagNavigation(np.eye(4),1,.40,.20,1.2)
        origin=planar(0.,0.,0.); tf=[1.,0.,.1,0.,0.,0.,1.]
        self.assertEqual(nav.observe(1,100,tf,origin)[0],'initialized')
        np.testing.assert_allclose(nav.maps[1],matrix_from_pose(tf))
        nav.observe(1,200,[.8,0,.1,0,0,0,1],planar(.25,0,0))
        self.assertAlmostEqual(nav.alignment[0,2],-.05)
        # A late first sighting of tag 2 uses the alignment valid at that capture.
        nav.observe(2,150,[.5,0,.1,0,0,0,1],planar(.15,0,0))
        self.assertAlmostEqual(nav.maps[2][0,3],.65)
        self.assertEqual(nav.observe(1,300,[2,0,.1,0,0,0,1],origin)[0],'map_jump_rejected')
        self.assertAlmostEqual(nav.alignment[0,2],-.05)

    def test_only_target_triggers_and_forward_range_is_not_slant_range(self):
        nav=TagNavigation(np.eye(4),2,.40,.20,1.2)
        origin=planar(0,0,0)
        nav.observe(1,100,[.3,.4,.2,0,0,0,1],origin)
        self.assertGreater(nav.step(100,origin,True)[0],0)
        nav.observe(2,150,[.45,.4,.2,0,0,0,1],origin)
        self.assertEqual(nav.step(500_000_150,origin,True),(0.,0.,'WAIT_TARGET'))
        nav.observe(2,500_000_200,[.43,.4,.2,0,0,0,1],origin)
        self.assertEqual(nav.step(520_000_200,planar(.04,0,0),False)[2],'TURN_LEFT')
        self.assertAlmostEqual(nav.trigger['forward_m'],.39)
        self.assertGreater(nav.step(540_000_200,planar(.04,0,0),True)[1],0)

    def test_no_observation_limit(self):
        nav=TagNavigation(np.eye(4),2,.4,.2,.70)
        self.assertEqual(nav.step(1,planar(.701,0.,0.),False),(0.,0.,'APPROACH_LIMIT'))
        self.assertEqual(nav.maps,{})

    def test_all_three_tags_are_mapped_but_only_the_selected_tag_can_trigger(self):
        pose = planar(0, 0, 0)
        for target in (1, 2, 3):
            with self.subTest(target=target):
                nav = TagNavigation(np.eye(4), target, .40, .20, 1.20)
                for tag in TAG_IDS:
                    if tag == target:
                        continue
                    reading = [.25, tag * .1, .17, 0, 0, 0, 1]
                    nav.observe(tag, 100, reading, pose)
                    np.testing.assert_allclose(nav.maps[tag], matrix_from_pose(reading))
                    self.assertEqual(nav.step(110, pose, True)[2], 'APPROACH')
                nav.observe(target, 120, [.35, 0, .17, 0, 0, 0, 1], pose)
                self.assertEqual(nav.step(125, pose, True)[2], 'TURN_LEFT')
                self.assertEqual(nav.trigger['tag_id'], target)
                self.assertEqual(set(nav.maps), {1, 2, 3})

    def test_completion_needs_distinct_stationary_odom_measurements(self):
        nav = TagNavigation(np.eye(4), 1, .4, .2, 1.)
        nav.phase = 'STOPPING'
        pose = planar(0., 0., 0.)
        nav.step(100, pose, True, 100)
        self.assertEqual(nav.step(400_000_100, pose, True, 100)[2], 'STOPPING')
        self.assertEqual(nav.step(450_000_100, pose, True, 400_000_100)[2], 'COMPLETE')


if __name__=='__main__':
    unittest.main()
