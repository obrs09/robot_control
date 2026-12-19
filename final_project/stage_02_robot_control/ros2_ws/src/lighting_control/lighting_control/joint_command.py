"""Validate a partial user request and send a complete, rate-limited mast trajectory."""
import argparse
import math
import sys
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from action_msgs.msg import GoalStatus
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS=['lift_joint','pan_joint','tilt_joint']

def main():
    parser=argparse.ArgumentParser(description='Move the lift (metres) and pan/tilt (degrees).')
    parser.add_argument('--lift',type=float);parser.add_argument('--pan-deg',type=float);parser.add_argument('--tilt-deg',type=float)
    parser.add_argument('--duration',type=float,default=2.0)
    args,ros_args=parser.parse_known_args()
    requested=[args.lift,None if args.pan_deg is None else math.radians(args.pan_deg),None if args.tilt_deg is None else math.radians(args.tilt_deg)]
    if all(v is None for v in requested):parser.error('Specify at least one joint.')
    limits=yaml.safe_load((Path(get_package_share_directory('lighting_description'))/'config/robot.yaml').read_text())['joints']
    if not math.isfinite(args.duration) or args.duration<=0:parser.error('Duration must be positive and finite.')
    for joint,value in zip(JOINTS,requested):
        if value is not None and (not math.isfinite(value) or not limits[joint]['lower']<=value<=limits[joint]['upper']):
            parser.error(f'{joint}: requested value is outside the configured limits.')
    rclpy.init(args=ros_args);node=rclpy.create_node('manual_joint_command')
    positions={};last_state=[0.0];stop=[None]
    def state(msg):positions.update(zip(msg.name,msg.position));last_state[0]=time.monotonic()
    node.create_subscription(JointState,'/joint_states',state,10)
    node.create_subscription(Bool,'/control/emergency_stopped',lambda m:stop.__setitem__(0,m.data),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client=ActionClient(node,FollowJointTrajectory,'/mast_controller/follow_joint_trajectory')
    try:
        deadline=time.monotonic()+10
        while time.monotonic()<deadline and (stop[0] is None or not all(j in positions for j in JOINTS)):
            rclpy.spin_once(node,timeout_sec=.1)
        if stop[0] is None or not all(j in positions for j in JOINTS):raise RuntimeError('No fresh joint state or safety supervisor. Start the simulation first.')
        if time.monotonic()-last_state[0]>1:raise RuntimeError('Joint feedback is stale.')
        if stop[0]:raise RuntimeError('Emergency stop is latched. Reset it before moving joints.')
        target=[positions[j] if v is None else v for j,v in zip(JOINTS,requested)]
        # Cubic interpolation with zero endpoint velocities peaks at 1.5*delta/T.
        duration=max(args.duration,max(1.6*abs(t-positions[j])/limits[j]['velocity'] for j,t in zip(JOINTS,target)))
        if not client.wait_for_server(timeout_sec=5):raise RuntimeError('Mast controller is not available.')
        goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=JOINTS
        point=JointTrajectoryPoint(positions=target,velocities=[0.0]*3)
        point.time_from_start.sec=int(duration);point.time_from_start.nanosec=int((duration-int(duration))*1e9)
        goal.trajectory.points=[point]
        sent=client.send_goal_async(goal);rclpy.spin_until_future_complete(node,sent,timeout_sec=5)
        if not sent.done() or not sent.result().accepted:raise RuntimeError('Joint goal was not accepted.')
        handle=sent.result();result=handle.get_result_async()
        deadline = time.monotonic() + duration + 8
        while not result.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if stop[0]:
                cancellation = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancellation, timeout_sec=2)
                raise RuntimeError('Joint motion interrupted by emergency stop.')
        if not result.done():
            cancellation = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancellation, timeout_sec=2)
            raise RuntimeError('Joint motion timed out.')
        feedback=result.result().result
        if result.result().status!=GoalStatus.STATUS_SUCCEEDED or feedback.error_code!=0:
            raise RuntimeError(feedback.error_string or f'Joint action did not succeed (status {result.result().status}, error {feedback.error_code}).')
        # Humble may report success after a topic replaces an action trajectory.
        # Also check that feedback reached the original requested target.
        if time.monotonic() - last_state[0] > 1:
            raise RuntimeError('Final joint feedback is stale.')
        if any(abs(positions[j] - value) > (.015 if j == 'lift_joint' else .03)
               for j, value in zip(JOINTS, target)):
            raise RuntimeError('Original target was not reached; another command may have interrupted it.')
        print(f'Joint motion completed (trajectory {duration:.2f} s): {dict(zip(JOINTS,target))}')
        return 0
    except RuntimeError as error:
        print(str(error), file=sys.stderr)
        return 1
    finally:node.destroy_node();rclpy.shutdown()

if __name__=='__main__':raise SystemExit(main())
