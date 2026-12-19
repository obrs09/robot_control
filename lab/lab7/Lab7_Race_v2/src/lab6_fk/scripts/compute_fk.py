#!/usr/bin/env python3
"""ROS 2 stateless forward-kinematics service."""

import rclpy
from rclpy.node import Node

from lab6_fk.srv import ComputeFK
from lite6_fk import forward_kinematics, pose_values


class ForwardKinematicsNode(Node):
    def __init__(self):
        super().__init__('lab6_forward_kinematics')
        self.service = self.create_service(ComputeFK, '/compute_fk', self.compute)
        self.get_logger().info('/compute_fk ready (input degrees, output metres and degrees).')

    def compute(self, request, response):
        try:
            position, rpy = pose_values(forward_kinematics(request.joint_angles))
            
            # print('fffff', position, rpy)
        except ValueError as error:
            response.success = False
            response.message = str(error)
            return response

        response.x, response.y, response.z = map(float, position)
        response.roll, response.pitch, response.yaw = map(float, rpy)
        response.success = True
        response.message = 'Nominal Lite 6 flange pose in the robot base frame.'
        return response


def main():
    rclpy.init()
    node = ForwardKinematicsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
