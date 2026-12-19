"""A late TF must not turn an expired image into a valid target estimate."""
import os
import time
import unittest
import rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from lighting_tracking_interfaces.msg import TagDetection, TagDetectionArray
from lighting_tag_perception.tracker_node import TargetTracker


class TrackerFreshnessTests(unittest.TestCase):
    def test_short_transform_delay_keeps_last_fresh_estimate(self):
        os.environ['ROS_DOMAIN_ID'] = '83'
        rclpy.init(args=[])
        tracker = TargetTracker()
        try:
            array = TagDetectionArray()
            array.header.frame_id = 'camera_optical_frame'
            array.header.stamp = tracker.get_clock().now().to_msg()
            tag = TagDetection()
            tag.id = 0
            tag.pose.position.z = 2.
            tag.pose.orientation.w = 1.
            array.detections = [tag]
            transform = TransformStamped()
            transform.header.frame_id = 'base_link'
            transform.child_frame_id = 'camera_optical_frame'
            transform.header.stamp = array.header.stamp
            transform.transform.rotation.w = 1.
            tracker.buffer.set_transform(transform, 'test')
            tracker.on_detections(array)
            self.assertTrue(tracker.status.valid)
            first_stamp = tracker.status.header.stamp
            array.header.stamp = tracker.get_clock().now().to_msg()
            tracker.on_detections(array)
            self.assertIsNotNone(tracker.pending)
            self.assertTrue(tracker.status.valid)
            self.assertEqual(tracker.status.header.stamp, first_stamp)
            transform.header.stamp = array.header.stamp
            tracker.buffer.set_transform(transform, 'test')
            tracker.try_transform()
            self.assertIsNone(tracker.pending)
            self.assertTrue(tracker.status.valid)
            self.assertEqual(tracker.status.header.stamp, array.header.stamp)
        finally:
            tracker.destroy_node()
            rclpy.shutdown()

    def test_image_expires_while_waiting_for_transform(self):
        os.environ['ROS_DOMAIN_ID'] = '83'
        rclpy.init(args=[])
        tracker = TargetTracker()
        try:
            array = TagDetectionArray()
            array.header.frame_id = 'camera_optical_frame'
            array.header.stamp = (tracker.get_clock().now() - Duration(seconds=.65)).to_msg()
            tag = TagDetection()
            tag.id = 0
            tag.pose.position.z = 2.
            tag.pose.orientation.w = 1.
            array.detections = [tag]
            tracker.on_detections(array)
            self.assertIsNotNone(tracker.pending)
            time.sleep(.15)
            transform = TransformStamped()
            transform.header.frame_id = 'base_link'
            transform.child_frame_id = 'camera_optical_frame'
            transform.transform.rotation.w = 1.
            tracker.buffer.set_transform_static(transform, 'test')
            tracker.try_transform()
            self.assertFalse(tracker.status.valid)
            self.assertEqual(tracker.status.reason, 'stale_image')
            self.assertIsNone(tracker.pending)
        finally:
            tracker.destroy_node()
            rclpy.shutdown()
