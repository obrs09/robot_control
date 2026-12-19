"""Publish all uniquely matched table objects in one station's arm base frame."""
from pathlib import Path

import message_filters
from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray
from lab6_pick_place.msg import CubeDetection
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformException, TransformListener

from .course import Course
from .table_memory import saved_pair
from .lab5_math import inverse, matrix_from_pose
from lab6_vision.geometry import load_individual_calibration, transform_to_matrix
from .stereo import table_matches


class TableVision(Node):
    def __init__(self):
        super().__init__('table_vision')
        course=Course(self.declare_parameter('course','').value)
        self.name_id=self.declare_parameter('station','').value
        self.st=course.stations[self.name_id]
        files = [Path(self.declare_parameter(key, '').value) for key in ('left_yaml', 'right_yaml')]
        self.cal = [load_individual_calibration(file) for file in files]
        self.get_logger().info(f'Station {self.name_id} stereo calibration: left={files[0]}, right={files[1]}')
        config = Path(get_package_share_directory('lab7_competition')) / 'config'
        memory = saved_pair(self.name_id, self.st, dict(zip(('left', 'right'), files)), config, course.hardware_dir)
        self.H = memory if memory is not None else [None, None]
        self.inv_tag=inverse(matrix_from_pose([*self.st['base_from_tag_xyz_m'],*self.st['base_from_tag_quat_xyzw']]))
        self.tf = None
        if memory is None:
            self.tf=Buffer()
            self.listener=TransformListener(self.tf,self)
        else:
            self.get_logger().info('Using recorded table extrinsics. Live table TF disabled.')
        self.bridge=CvBridge()
        self.publisher=self.create_publisher(PoseArray,'table_objects',10)
        self.single=self.create_publisher(CubeDetection,'stereo/cube_detection',10)
        self.subs=[message_filters.Subscriber(self,Image,f'stereo/{side}/image_raw',
                    qos_profile=qos_profile_sensor_data) for side in ('left','right')]
        self.sync=message_filters.ApproximateTimeSynchronizer(self.subs,queue_size=10,slop=.10)
        self.sync.registerCallback(self.pair)

    def pair(self,left,right):
        for i,(msg,side) in enumerate(zip((left,right),('left','right'))):
            if self.tf is None:
                if msg.header.frame_id != f'{self.name_id}_camera_{side}' or (msg.width, msg.height) != (1280, 720):
                    raise ValueError(f'{side}: image frame or size differs from recorded camera setup')
                continue
            tag=f'{self.name_id}_tag_{side}'
            try:
                tf=self.tf.lookup_transform(msg.header.frame_id,tag,Time())
                self.H[i]=transform_to_matrix(tf)@self.inv_tag
            except TransformException:
                # Cameras and the physical tag are fixed to this workstation.
                if self.H[i] is None:
                    return
        cameras=[(*cal,H) for cal,H in zip(self.cal,self.H)]
        images=[self.bridge.imgmsg_to_cv2(msg,'bgr8') for msg in (left,right)]
        msg=PoseArray()
        msg.header.stamp=left.header.stamp
        msg.header.frame_id=self.name_id+'_base'
        matches=table_matches(*images,cameras,self.st)
        for xyz,_,_,_ in matches:
            pose=Pose()
            pose.position.x,pose.position.y,pose.position.z=map(float,xyz)
            pose.orientation.w=1.0
            msg.poses.append(pose)
        self.publisher.publish(msg)
        if len(matches)==1:
            xyz,uvl,uvr,err=matches[0]
            tag_xyz=self.inv_tag[:3,:3]@xyz+self.inv_tag[:3,3]
            single=CubeDetection()
            single.header.stamp=left.header.stamp
            single.header.frame_id=self.name_id+'_tag_left'
            single.position.x,single.position.y,single.position.z=map(float,tag_xyz)
            single.left_pixel=list(map(float,uvl))
            single.right_pixel=list(map(float,uvr))
            single.reprojection_error_px=list(map(float,err))
            self.single.publish(single)


def main():
    rclpy.init()
    node=TableVision()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
