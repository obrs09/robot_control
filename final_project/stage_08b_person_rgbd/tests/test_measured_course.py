from types import SimpleNamespace
import time
import unittest
from unittest.mock import patch

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.time import Time
from std_srvs.srv import Trigger
from lighting_person_rgbd.course import MeasuredCourse


class TestMeasuredCourse(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=[])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node=MeasuredCourse()
        self.addCleanup(self.node.destroy_node)
        self.now=8_000_000_000
        clock=SimpleNamespace(now=lambda:Time(nanoseconds=self.now))
        patcher=patch.object(self.node,'get_clock',return_value=clock)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.node.pose=np.zeros(3)
        self.node.stopped=False
        self.node.nav=SimpleNamespace(motion_permitted=True)

    def start(self):
        self.node.stamp=self.now
        self.node.nav_arrival=self.node.arrival=time.monotonic()
        return self.node.start(Trigger.Request(),Trigger.Response())

    def observe(self,point,at):
        m=PointStamped()
        m.header.frame_id='orbit_map'
        m.header.stamp=Time(nanoseconds=at).to_msg()
        m.point.x,m.point.y,m.point.z=point
        self.node.measure(m)

    def test_only_fresh_positions_can_start_and_loss_stops(self):
        self.assertFalse(self.start().success)
        for j in range(7):
            self.now+=100_000_000
            self.observe([2.8+.01*j,.4,.9],self.now)
        self.observe([4.8,1.4,.9],self.now)  # Duplicate exposure is ignored.
        self.assertTrue(self.start().success)
        np.testing.assert_allclose(self.node.orbit_center,[2.83,.4,.9])
        self.assertEqual(len(set(self.node.lock_stamps)),7)
        self.assertFalse(self.start().success)
        self.now+=600_000_000
        self.node.tick()
        self.assertEqual((self.node.phase,self.node.reason),('stopped','person_measurement_stale'))
        self.assertFalse(self.start().success)


if __name__=='__main__':
    unittest.main()
