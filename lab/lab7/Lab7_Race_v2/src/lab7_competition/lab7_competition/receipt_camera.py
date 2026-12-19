"""Optional on-vehicle ROS image counter for a narrow, backlit receiving aperture."""
import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import UInt32
from .course import Course
from .receipt import PassageCounter


class ReceiptCamera(Node):
    def __init__(self):
        super().__init__('receipt_camera')
        course=Course(self.declare_parameter('course','').value)
        cfg=course.mobile['receipt_camera']
        self.roi=tuple(int(x) for x in cfg['roi_xywh'])
        self.threshold=int(cfg['dark_threshold'])
        self.counter=PassageCounter(cfg['clear_fraction'],cfg['blocked_fraction'],cfg['samples'])
        self.last_stamp=-1
        self.bridge=CvBridge()
        self.pub=self.create_publisher(UInt32,course.mobile['receipt_topic'],10)
        self.create_subscription(Image,cfg['image_topic'],self.image,qos_profile_sensor_data)

    def image(self,msg):
        stamp=Time.from_msg(msg.header.stamp).nanoseconds
        age=(self.get_clock().now().nanoseconds-stamp)*1e-9
        if stamp<=self.last_stamp or not 0<=age<=.5:
            return
        x,y,w,h=self.roi
        if min(x,y)<0 or min(w,h)<=0 or x+w>msg.width or y+h>msg.height:
            return
        self.last_stamp=stamp
        image=self.bridge.imgmsg_to_cv2(msg,'bgr8')[y:y+h,x:x+w]
        darkness=float(np.mean(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)<self.threshold))
        count=self.counter.observe(darkness)
        if count is not None:
            self.pub.publish(UInt32(data=count))


def main():
    rclpy.init()
    node=ReceiptCamera()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
