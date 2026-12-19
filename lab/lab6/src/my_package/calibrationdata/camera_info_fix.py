
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo


class CameraInfoFix(Node):
    def __init__(self):
        super().__init__('camera_info_fix')

        self.sub = self.create_subscription(
            CameraInfo,
            '/camera/camera_info_raw',
            self.callback,
            10
        )

        self.pub = self.create_publisher(
            CameraInfo,
            '/camera/camera_info',
            10
        )

    def callback(self, msg):
        msg.header.frame_id = 'camera'
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = CameraInfoFix()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
