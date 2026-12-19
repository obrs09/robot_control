"""Start Nav2 only after the robot, camera and target TF are operational."""
import os
import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool


def main():
    rclpy.init()
    node = rclpy.create_node('nav2_start')
    ready = [False]
    node.create_subscription(Bool, '/tag_localization/ready', lambda m: ready.__setitem__(0, m.data),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    deadline = time.monotonic()+90
    while rclpy.ok() and not ready[0] and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
    if not ready[0]: raise SystemExit('Nav2 was not started: target localization is unavailable')
    os.execvp('ros2', ['ros2', 'launch', 'lighting_nav2_bringup', 'servers.launch.py'])
