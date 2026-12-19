"""Change both tag-plane offsets as one ROS parameter transaction."""
import argparse
import json
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically
from .target_math import validate_offsets


def main():
    parser = argparse.ArgumentParser(description='Illumination point in meters, seen facing the AprilTag')
    parser.add_argument('--right', type=float, required=True)
    parser.add_argument('--up', type=float, required=True)
    args = parser.parse_args()
    try:
        validate_offsets(args.right, args.up)
    except ValueError as error:
        parser.error(str(error))
    # The server remains the authority, including motion/freshness guards.
    rclpy.init(args=[])
    node = Node('illumination_point_command')
    try:
        client = node.create_client(SetParametersAtomically, '/illumination_target/set_parameters_atomically')
        if not client.wait_for_service(timeout_sec=8.):
            raise RuntimeError('6B is not running in this ROS domain, or target node is unavailable')
        req = SetParametersAtomically.Request(parameters=[
            Parameter('offset_right_m', value=args.right).to_parameter_msg(),
            Parameter('offset_up_m', value=args.up).to_parameter_msg()])
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        if not future.done(): raise RuntimeError('Parameter service did not respond')
        result = future.result().result
        print(json.dumps({'accepted':result.successful, 'reason':result.reason,
                          'right_m':args.right, 'up_m':args.up}, ensure_ascii=False))
        if not result.successful: raise SystemExit(2)
    except RuntimeError as error:
        parser.exit(2, str(error)+'\n')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__': main()
