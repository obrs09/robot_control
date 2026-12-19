#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped


class OdomPath(Node):

    def __init__(self):
        super().__init__('odom_path')

        self.path_pub = self.create_publisher(
            Path,
            '/odom_path',
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.path = Path()

    def odom_callback(self, msg):

        pose = PoseStamped()

        pose.header = msg.header
        pose.pose = msg.pose.pose

        self.path.header = msg.header
        self.path.poses.append(pose)

        self.path_pub.publish(self.path)


def main(args=None):

    rclpy.init(args=args)

    node = OdomPath()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()