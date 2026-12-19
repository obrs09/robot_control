"""Publish an image-stamped result for every processed RGB frame, including misses."""
import json
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from .detector import PersonDetector


def bgr_image(msg):
    pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width*3].reshape(msg.height, msg.width, 3)
    if msg.encoding == 'rgb8':
        return cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    if msg.encoding == 'bgr8':
        return pixels
    raise ValueError('Unsupported image encoding '+msg.encoding)


class DetectionNode(Node):
    def __init__(self):
        super().__init__('yolox_person_detector')
        self.detector = PersonDetector()
        self.output = self.create_publisher(String, '/person/detections', 40)
        qos = QoSProfile(depth=30, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/base_camera/vision/image', self.on_image, qos)

    def on_image(self, msg):
        start = time.monotonic()
        boxes = self.detector.detect(bgr_image(msg))
        stamp = msg.header.stamp
        self.output.publish(String(data=json.dumps(dict(stamp_ns=stamp.sec*10**9+stamp.nanosec,
            frame=msg.header.frame_id, width=msg.width, height=msg.height, candidates=boxes,
            inference_ms=1000*(time.monotonic()-start)), allow_nan=False)))


def main():
    rclpy.init()
    node = DetectionNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
