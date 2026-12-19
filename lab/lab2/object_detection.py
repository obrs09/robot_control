"""Lab 2, Week 2, Part 2: Object detection ROS 2 node.

Subscribes to the rectified camera image, runs the black-cube detection
pipeline (thresholding -> component labeling -> edge detection -> Hough
transforms), extracts each object's centroid (u, v), logs it, and republishes
an annotated image.

The actual image-processing pipeline lives in ``detection.py`` so it can be
developed and tested offline (see ``detect_image.py``) without a ROS or camera
setup.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import cv2

from code.detection import detect_black_objects, annotate


class ObjectDetection(Node):
    def __init__(self):
        super().__init__('object_detection')

        self.sub = self.create_subscription(
            Image, '/camera/image_rect', self.listener_callback, 10)
        self.image_pub = self.create_publisher(
            Image, '/object_detection/image', 10)
        self.centroid_pub = self.create_publisher(
            PointStamped, '/object_detection/centroid', 10)

        self.bridge = CvBridge()
        self.show = True  # set False when running headless

    def listener_callback(self, msg):
        current_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

        detections, _ = detect_black_objects(current_frame)

        for i, det in enumerate(detections):
            u, v = det.centroid
            self.get_logger().info(
                f'object #{i}: centroid (u,v)=({u:.1f}, {v:.1f}), '
                f'area={det.area}px')

            point = PointStamped()
            point.header = msg.header
            point.point.x = float(u)   # image u coordinate (pixels)
            point.point.y = float(v)   # image v coordinate (pixels)
            point.point.z = 0.0        # depth filled in after stereo triangulation
            self.centroid_pub.publish(point)

        annotated = annotate(current_frame, detections)
        self.image_pub.publish(self.bridge.cv2_to_imgmsg(annotated, 'bgr8'))

        if self.show:
            cv2.imshow('object_detection', annotated)
            cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()