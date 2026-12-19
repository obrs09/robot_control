"""Synthetic ROS messages; no ROS node, topics or simulator need to be running."""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import json
import numpy as np
from builtin_interfaces.msg import Time
from std_msgs.msg import Header
from tf2_ros import TransformException
from lighting_person_rgbd import localizer


class QueueTests(unittest.TestCase):
    def setUp(self):
        self.node=SimpleNamespace(pending={},last=-1,clock_seen=-1,tf=Mock(),positions=Mock(),status=Mock())
        self.now=1_430_000_000
        self.node.get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=self.now))
        self.node.drain=lambda: localizer.Localizer.drain(self.node)
        self.node.estimate=lambda *args:(np.array([1.,2.,3.]),{})
        for target in ("depth_metres","transform_matrix"):
            replace=patch.object(localizer,target,return_value=None);replace.start();self.addCleanup(replace.stop)

    def bundle(self,ns):
        sec,nano=divmod(ns,1_000_000_000)
        h=Header(frame_id=localizer.OPTICAL,stamp=Time(sec=sec,nanosec=nano))
        info=SimpleNamespace(header=h,k=np.eye(3).flat[:],width=10,height=10)
        return {"boxes":dict(stamp_ns=ns,frame=localizer.OPTICAL,width=10,height=10,
                             candidates=[{"box":[1,2,4,8]}]),"depth":info,"depth_info":info,"rgb_info":info}

    def test_missing_depth_does_not_block_new_frame_and_late_old_data_is_ignored(self):
        old,new=1_000_000_000,1_400_000_000
        self.node.pending[old]=self.bundle(old);del self.node.pending[old]["depth"]
        for k,v in reversed(list(self.bundle(new).items())):
            localizer.Localizer.store(self.node,new,k,v)
        self.assertEqual(self.node.last,new);self.assertFalse(self.node.pending)
        self.assertEqual(json.loads(self.node.status.publish.call_args.args[0].data)["superseded_frames"],1)
        self.assertEqual(self.node.positions.publish.call_count,1)
        localizer.Localizer.store(self.node,old,"depth",self.bundle(old)["depth"])
        self.assertEqual(self.node.positions.publish.call_count,1)

    def test_unavailable_new_transform_preserves_new_bundle_until_next_tick(self):
        old,new=1_100_000_000,1_420_000_000
        self.node.pending={old:self.bundle(old),new:self.bundle(new)}
        self.node.tf.lookup_transform.side_effect=[TransformException("late"),Mock(),Mock()]
        self.node.drain();self.assertEqual(self.node.last,old);self.assertIn(new,self.node.pending)
        self.node.drain();self.assertEqual(self.node.last,new)
        rows=[json.loads(c.args[0].data) for c in self.node.status.publish.call_args_list]
        self.assertEqual([r["stamp_ns"] for r in rows],[old,new])

    def test_late_old_transform_cannot_hold_or_replace_new_position(self):
        old,new=1_030_000_000,1_420_000_000
        self.node.pending[old]=self.bundle(old)
        self.node.tf.lookup_transform.side_effect=TransformException("waiting for old exposure")
        self.node.drain();self.assertIn(old,self.node.pending)
        self.node.pending[new]=self.bundle(new)
        self.node.tf.lookup_transform.side_effect=None
        self.node.drain();self.assertEqual(self.node.last,new)
        self.assertFalse(self.node.pending)
        localizer.Localizer.store(self.node,old,"boxes",self.bundle(old)["boxes"])
        self.assertEqual(self.node.positions.publish.call_count,1)

    def test_stale_data_and_clock_reset(self):
        self.node.pending[1]={};self.node.drain()
        row=json.loads(self.node.status.publish.call_args.args[0].data)
        self.assertFalse(row["valid"]);self.assertEqual(row["reason"],"rgbd_inputs_or_tf_stale")
        self.node.pending[2]={};self.now=0;self.node.drain()
        self.assertFalse(self.node.pending);self.assertEqual(self.node.last,-1)


if __name__=="__main__": unittest.main()
