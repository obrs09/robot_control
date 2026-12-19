import json
from unittest import TestCase
from unittest.mock import patch

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from lighting_person_rgbd.config import MAP, OPTICAL
from lighting_person_rgbd.localizer import Localizer


class ExposureMatching(TestCase):
    def test_one_nanosecond_difference_never_pairs(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        node=Localizer()
        self.addCleanup(node.destroy_node)
        at=node.get_clock().now().nanoseconds
        time=Time(nanoseconds=at).to_msg()
        depth=Image(width=36,height=54,step=36*4,encoding='32FC1',
                    data=np.ones((54,36),np.float32).tobytes())
        depth.header.frame_id=OPTICAL
        depth.header.stamp=time
        info=CameraInfo(width=36,height=54,k=[40.,0.,17.5,0.,40.,26.5,0.,0.,1.])
        info.header=depth.header
        node.store(at,'depth',depth)
        node.store(at,'rgb_info',info)
        node.store(at,'depth_info',info)
        candidate=dict(frame=OPTICAL,width=36,height=54,candidates=[{'box':[2,3,34,51]}])
        tf=TransformStamped()
        tf.transform.rotation.w=1.
        with patch.object(node.tf,'lookup_transform',return_value=tf), \
             patch('lighting_person_rgbd.localizer.locate',return_value=(np.array([1.,2.,3.]),{})) as locate, \
             patch.object(node.positions,'publish') as position,patch.object(node.status,'publish') as status:
            node.boxes(String(data=json.dumps(dict(candidate,stamp_ns=at+1))))
            locate.assert_not_called()
            position.assert_not_called()
            node.boxes(String(data=json.dumps(dict(candidate,stamp_ns=at))))
            position.assert_called_once()
            point=position.call_args.args[0]
            self.assertEqual(point.header.frame_id,MAP)
            self.assertEqual(point.header.stamp,time)
            record=json.loads(status.call_args.args[0].data)
            self.assertTrue(record['valid'])
            self.assertEqual(record['rgb_depth_dt_ns'],0)
