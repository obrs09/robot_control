"""Normalize the known Gazebo sensor frame without changing scan timestamps."""
from copy import deepcopy
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanAdapter(Node):
    def __init__(self):
        super().__init__('scan_adapter')
        self.output = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/lidar/scan_raw', self.receive, qos_profile_sensor_data)
        # URDF-to-SDF fixed-joint reduction may attach the sensor to base_link;
        # Gazebo still reports samples in the sensor's offset coordinate frame.
        self.frames = {'lidar_link', 'lighting_robot/lidar_link', 'lighting_robot/lidar_link/lidar_sensor',
                       'lighting_robot/base_link/lidar_sensor'}
        self.warned = set()

    def receive(self, scan):
        if scan.header.frame_id not in self.frames:
            if scan.header.frame_id not in self.warned:
                self.get_logger().error('Unexpected lidar frame: '+scan.header.frame_id)
                self.warned.add(scan.header.frame_id)
            return
        output = deepcopy(scan)
        output.header.frame_id = 'lidar_link'
        self.output.publish(output)


def main():
    rclpy.init()
    node = ScanAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
