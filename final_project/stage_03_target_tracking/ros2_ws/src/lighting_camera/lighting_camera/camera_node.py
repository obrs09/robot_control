"""Publish synchronized optical-frame image + known simulation CameraInfo."""
from copy import deepcopy
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from lighting_camera.model import intrinsics


class CameraParameters(Node):
    def __init__(self):
        super().__init__('camera_parameters')
        defaults = {'width': 640, 'height': 480, 'horizontal_fov': 1.05,
                    'optical_frame': 'camera_optical_frame'}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.width = self.get_parameter('width').value
        self.height = self.get_parameter('height').value
        self.frame = self.get_parameter('optical_frame').value
        k = intrinsics(self.width, self.height, self.get_parameter('horizontal_fov').value)
        self.info = CameraInfo()
        self.info.width, self.info.height = self.width, self.height
        self.info.distortion_model = 'plumb_bob'
        self.info.d = [0.] * 5
        self.info.k = k.ravel().tolist()
        self.info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        self.info.p = [k[0, 0], 0., k[0, 2], 0., 0., k[1, 1], k[1, 2], 0., 0., 0., 1., 0.]
        self.image_pub = self.create_publisher(Image, '/vision/image', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, '/vision/camera_info', qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f'Simulation pinhole camera {self.width}x{self.height}, fx={k[0,0]:.3f}; zero distortion')

    def on_image(self, image):
        if (image.width, image.height) != (self.width, self.height):
            self.get_logger().error('Image size does not match camera parameters; refusing to publish incorrect calibration.',
                                    throttle_duration_sec=5.)
            return
        # The URDF supplies the actual camera_link -> optical_frame rotation.
        # Only the message label changes: pixel data already use optical axes.
        image.header.frame_id = self.frame
        info = deepcopy(self.info)
        info.header = deepcopy(image.header)
        self.info_pub.publish(info)
        self.image_pub.publish(image)


def main():
    rclpy.init()
    node = CameraParameters()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

