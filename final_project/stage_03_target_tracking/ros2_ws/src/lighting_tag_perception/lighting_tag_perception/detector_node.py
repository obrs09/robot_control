from copy import deepcopy
import cv2
import numpy as np
import message_filters
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image, CameraInfo
from lighting_tracking_interfaces.msg import TagDetection, TagDetectionArray
from lighting_tag_perception.detector import TagDetector
from lighting_tag_perception.geometry import fill_pose


class AprilTagDetector(Node):
    def __init__(self):
        super().__init__('apriltag_detector')
        for key, value in {'tag_size': .32, 'min_side_px': 16., 'max_error_px': 1.5}.items():
            self.declare_parameter(key, value)
        self.detector = TagDetector(**{key: self.get_parameter(key).value
                                     for key in ('tag_size', 'min_side_px', 'max_error_px')})
        self.bridge = CvBridge()
        self.pub = self.create_publisher(TagDetectionArray, '/tags/detections', 10)
        self.debug_pub = self.create_publisher(Image, '/tags/debug_image', qos_profile_sensor_data)
        self.image_sub = message_filters.Subscriber(self, Image, '/vision/image', qos_profile=qos_profile_sensor_data)
        self.info_sub = message_filters.Subscriber(self, CameraInfo, '/vision/camera_info', qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.TimeSynchronizer([self.image_sub, self.info_sub], 5)
        self.sync.registerCallback(self.on_frame)
        self.get_logger().info('Detecting AprilTag 36h11; image and CameraInfo must have identical timestamps')

    def on_frame(self, image, info):
        detections = TagDetectionArray()
        detections.header = deepcopy(image.header)
        try:
            if image.header.frame_id != info.header.frame_id or (image.width, image.height) != (info.width, info.height):
                raise ValueError('Image / CameraInfo frame or dimensions mismatch')
            if info.distortion_model != 'plumb_bob':
                raise ValueError('Only plumb_bob camera parameters are supported')
            gray = self.bridge.imgmsg_to_cv2(image, desired_encoding='mono8')
            k = np.array(info.k).reshape(3, 3)
            observations = self.detector.detect(gray, k, info.d)
            debug = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            for observation in observations:
                message = TagDetection()
                message.id = observation.tag_id
                matrix = np.eye(4)
                matrix[:3, :3], matrix[:3, 3] = observation.rotation, observation.translation
                fill_pose(message.pose, matrix)
                message.reprojection_error_px = observation.error
                message.corners_px = observation.corners.ravel().tolist()
                detections.detections.append(message)
                cv2.polylines(debug, [observation.corners.astype(np.int32)], True, (0, 255, 0), 2)
                corner = observation.corners[0].astype(int)
                label = f'ID {message.id}  {np.linalg.norm(observation.translation):.2f} m'
                cv2.putText(debug, label, (int(corner[0]), max(18, int(corner[1])-8)),
                            cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 255, 0), 1, cv2.LINE_AA)
                cv2.drawFrameAxes(debug, k, np.array(info.d),
                                 cv2.Rodrigues(observation.rotation)[0], observation.translation, .1)
            debug_msg = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
            debug_msg.header = deepcopy(image.header)
            self.debug_pub.publish(debug_msg)
        except (ValueError, cv2.error, TypeError, CvBridgeError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.)
        self.pub.publish(detections)


def main():
    rclpy.init()
    node = AprilTagDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

