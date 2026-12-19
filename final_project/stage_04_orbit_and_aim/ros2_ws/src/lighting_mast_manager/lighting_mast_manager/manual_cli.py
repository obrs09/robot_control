"""Route lift-only changes without disabling aim; explicit angles use manual mode."""
import argparse
import math
import sys
import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_srvs.srv import SetBool
from lighting_aim_interfaces.msg import MastStatus
from lighting_aim_interfaces.srv import MoveMast, MoveLift


def main():
    parser = argparse.ArgumentParser(description='Change lift while aiming, or manually move selected joints')
    parser.add_argument('--lift', type=float)
    parser.add_argument('--pan-deg', type=float)
    parser.add_argument('--tilt-deg', type=float)
    parser.add_argument('--duration', type=float, default=2.)
    options = parser.add_mutually_exclusive_group()
    options.add_argument('--manual', action='store_true', help='Disable aiming, including for lift-only moves')
    options.add_argument('--keep-aim', action='store_true', help='Require automatic aim and a lift-only request')
    args = parser.parse_args()
    values = (args.lift, args.pan_deg, args.tilt_deg)
    if all(value is None for value in values):
        parser.error('Specify at least one joint')
    if any(value is not None and not math.isfinite(value) for value in values):
        parser.error('Joint values must be finite')
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('Duration must be positive and finite')
    lift_only = args.lift is not None and args.pan_deg is None and args.tilt_deg is None
    if args.keep_aim and not lift_only:
        parser.error('--keep-aim accepts only --lift; pan/tilt are calculated automatically')
    rclpy.init(args=[])
    node = rclpy.create_node('managed_manual_joints')
    latest = [None]
    node.create_subscription(MastStatus, '/mast/status', lambda m: latest.__setitem__(0, m),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def call(client, request):
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('Start the updated stage-4 simulation first')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if not future.done():
            raise RuntimeError('Joint service response timed out')
        return future.result()

    try:
        deadline = time.monotonic()+5.
        while latest[0] is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if latest[0] is None:
            raise RuntimeError('No mast status; start the updated stage-4 simulation first')
        keep_aim = args.keep_aim or (lift_only and not args.manual and latest[0].mode == 'auto')
        if keep_aim:
            # No implicit enable: an emergency reset must still require explicit ON.
            client = node.create_client(MoveLift, '/mast/move_lift')
            response = call(client, MoveLift.Request(lift_m=args.lift, duration_sec=args.duration))
        else:
            mode = node.create_client(SetBool, '/aim/set_enabled')
            if not call(mode, SetBool.Request(data=False)).success:
                raise RuntimeError('Could not switch to manual mode')
            client = node.create_client(MoveMast, '/mast/move_manual')
            request = MoveMast.Request()
            request.set_lift, request.set_pan, request.set_tilt = [v is not None for v in values]
            request.lift_m = args.lift if args.lift is not None else 0.
            request.pan_rad = math.radians(args.pan_deg) if args.pan_deg is not None else 0.
            request.tilt_rad = math.radians(args.tilt_deg) if args.tilt_deg is not None else 0.
            request.duration_sec = args.duration
            response = call(client, request)
        if not response.accepted:
            raise RuntimeError(response.message)
        deadline = time.monotonic()+response.duration_sec*6+10
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            status = latest[0]
            if status and status.request_id > response.request_id:
                raise RuntimeError('Joint request superseded')
            if status and status.request_id == response.request_id and status.request_complete:
                if not status.request_success:
                    raise RuntimeError(status.request_message or status.message)
                print('Lift move completed. Automatic aim remains ON.' if keep_aim else
                      'Manual joint move completed. Automatic aim remains OFF.')
                return 0
        raise RuntimeError('Timed out waiting for joint completion')
    except RuntimeError as error:
        print(str(error), file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

