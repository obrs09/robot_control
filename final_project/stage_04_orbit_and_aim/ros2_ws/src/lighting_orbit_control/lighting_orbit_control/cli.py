"""Human-facing CLI for one finite arc, explicit cancellation and status."""
import argparse
import math
import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from lighting_orbit_interfaces.msg import OrbitStatus
from lighting_orbit_interfaces.srv import RunOrbit


def main():
    parser = argparse.ArgumentParser(description='Drive a finite arc on the front side of the AprilTag')
    parser.add_argument('action', choices=['start', 'stop', 'status'])
    parser.add_argument('--radius', type=float, default=2., help='Horizontal radius in metres (1.5..3.5)')
    parser.add_argument('--speed', type=float, default=.15, help='Maximum forward speed, m/s (.04...20)')
    parser.add_argument('--angle', type=float, default=20., help='Arc sweep in degrees (5..60, within front sector)')
    parser.add_argument('--direction', choices=['ccw', 'cw'], default='ccw', help='Direction viewed from above')
    parser.add_argument('--no-wait', action='store_true', help='Return after acceptance; the finite arc continues')
    args = parser.parse_args()
    # Keep ROS alive while Python handles Ctrl+C so cancellation can be sent
    # before destroying the client context.
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('orbit_cli')
    data = {'status': None}
    node.create_subscription(OrbitStatus, '/orbit/status', lambda m: data.update(status=m),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = node.create_client(RunOrbit, '/orbit/run')

    def wait(predicate, timeout):
        deadline = time.monotonic()+timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if predicate():
                return True
            rclpy.spin_once(node, timeout_sec=.05)
        return predicate()

    def call(request):
        if not client.wait_for_service(timeout_sec=5.):
            raise RuntimeError('Orbit service unavailable. Start run_orbit_sim.sh first.')
        future = client.call_async(request)
        if not wait(future.done, 5.):
            raise RuntimeError('Orbit service timed out')
        return future.result()

    exit_code = 0
    owns_request = False
    try:
        if args.action == 'status':
            if not wait(lambda: data['status'] is not None, 5.):
                raise RuntimeError('No orbit status; start run_orbit_sim.sh first')
            status = data['status']
            print(f'{status.state}: {status.reason}; {math.degrees(status.progress_rad):.1f}/'
                  f'{math.degrees(status.requested_angle_rad):.1f} deg; radius {status.measured_radius_m:.3f} m')
        else:
            owns_request = args.action == 'start' and not args.no_wait
            response = call(RunOrbit.Request(start=args.action == 'start', radius_m=args.radius,
                speed_mps=args.speed, angle_rad=math.radians(args.angle),
                direction=1 if args.direction == 'ccw' else -1))
            print(response.message, flush=True)
            if not response.accepted:
                owns_request = False
                exit_code = 1
            elif args.action == 'start' and not args.no_wait:
                owns_request = True
                last_state, last_print = '', 0.
                deadline = time.monotonic()+max(180., 6.*args.radius*math.radians(args.angle)/args.speed+120.)
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=.1)
                    status = data['status']
                    if status is None or status.request_id != response.request_id:
                        continue
                    if status.state != last_state or time.monotonic()-last_print > 2.:
                        print(f'{status.state}: {math.degrees(status.progress_rad):.1f}/'
                              f'{args.angle:.1f} deg, radius {status.measured_radius_m:.3f} m, '
                              f'{status.reason}', flush=True)
                        last_state, last_print = status.state, time.monotonic()
                    if status.complete:
                        owns_request = False
                        exit_code = 0 if status.success else 1
                        break
                else:
                    call(RunOrbit.Request(start=False))
                    owns_request = False
                    raise RuntimeError('Wait timed out; the arc was stopped')
    except KeyboardInterrupt:
        if owns_request:
            call(RunOrbit.Request(start=False))
            print('Arc cancelled; base stopped.', flush=True)
        exit_code = 130
    except (RuntimeError, ValueError) as error:
        print(str(error), flush=True)
        exit_code = 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)
