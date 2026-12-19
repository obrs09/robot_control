"""Inspect / reset the protection latch; never bypass it."""
import argparse
import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_srvs.srv import Trigger
from lighting_navigation_interfaces.msg import ObstacleStatus


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=['status', 'reset'])
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('navigation_cli')
    code = 0
    try:
        if args.action == 'reset':
            client = node.create_client(Trigger, '/navigation/reset_stop')
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError('Start the stage-5 simulation first')
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            if not future.done():
                raise RuntimeError('Reset request timed out')
            print(future.result().message)
            code = 0 if future.result().success else 1
        else:
            data = []
            node.create_subscription(ObstacleStatus, '/navigation/status', data.append,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            deadline = time.monotonic()+5
            while not data and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
            if not data:
                raise RuntimeError('No stage-5 protection status')
            msg = data[-1]
            print(f'{msg.state}: {msg.reason}; scale={msg.speed_scale:.2f}, '
                  f'path clearance={msg.clearance_m:.3f} m, scan age={msg.scan_age_sec:.3f} s, '
                  f'latched={msg.stop_latched}')
    except RuntimeError as error:
        print(error)
        code = 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)
