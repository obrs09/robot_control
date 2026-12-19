import json
import time
from unittest import TestCase
from unittest.mock import patch
import rclpy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from lighting_person_follow.fixture import WalkingFixture
from lighting_person_follow.follower import Follower
from lighting_person_follow.walk import DURATION


class EntryPointTests(TestCase):
    def setUp(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)

    def test_auto_walk_waits_for_tracker_and_finishes_with_stationary_fixture(self):
        node=WalkingFixture()
        self.addCleanup(node.destroy_node)
        now=1_000_000_000
        for publisher in node.outputs.values():
            p=patch.object(publisher,'get_subscription_count',return_value=1)
            p.start(); self.addCleanup(p.stop)
        with patch.object(node.get_clock(),'now',side_effect=lambda:Time(nanoseconds=now)), \
             patch.object(node.outputs['walk_x'],'publish') as forward:
            node.tick()
            self.assertEqual(node.phase,'waiting')
            node.robot_ready(String(data=json.dumps(dict(ready=True))))
            now+=1_499_000_000
            node.tick()
            self.assertEqual(node.phase,'waiting')
            now+=1_000_000
            node.tick()
            self.assertEqual(node.phase,'walking')
            self.assertGreater(forward.call_args.args[0].data,0.)
            now+=int(DURATION['straight']*1e9)
            node.tick()
            self.assertEqual(node.phase,'complete')
            self.assertEqual(forward.call_args.args[0].data,0.)

    def test_stale_rgbd_holds_the_chassis_with_navigation_available(self):
        node=Follower()
        self.addCleanup(node.destroy_node)
        now=3_000_000_000
        node.pose=[0.,0.,0.]
        node.received=time.monotonic()
        for i in range(3): node.track.observe(now-(2-i)*100_000_000,[2.6,0.,1.1])
        with patch.object(node,'ready',return_value=True),patch.object(node.velocity,'publish') as velocity, \
             patch.object(node.ref,'publish') as ref, \
             patch.object(node.get_clock(),'now',side_effect=lambda:Time(nanoseconds=now)):
            node.stamp=now
            node.tick()
            self.assertGreater(velocity.call_args.args[0].linear.x,0.)
            node.stop(Trigger.Request(),Trigger.Response())
            node.tick()
            self.assertEqual(velocity.call_args.args[0].linear.x,0.)
            self.assertTrue(ref.call_args.args[0].valid)
            node.start(Trigger.Request(),Trigger.Response())
            now+=550_000_000; node.stamp=now
            node.tick()
            self.assertFalse(ref.call_args.args[0].valid)
            self.assertEqual(velocity.call_args.args[0].linear.x,0.)
            self.assertEqual(velocity.call_args.args[0].angular.z,0.)
