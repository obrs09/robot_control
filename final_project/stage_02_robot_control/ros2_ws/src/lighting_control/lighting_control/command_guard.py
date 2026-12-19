"""Stage 2 command source, wall-clock watchdog, and latched emergency stop."""
import math
import time
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

MAST_JOINTS=['lift_joint','pan_joint','tilt_joint']

class CommandGuard(Node):
    def __init__(self):
        super().__init__('command_guard')
        self.declare_parameter('command_timeout',0.35)
        self.declare_parameter('max_linear',0.25)
        self.declare_parameter('max_angular',0.7)
        self.last_input=0.0;self.request=Twist();self.stopped=False
        self.joints={};self.hold_sent=False
        self.output=self.create_publisher(Twist,'/base_controller/cmd_vel_unstamped',1)
        self.hold_output=self.create_publisher(JointTrajectory,'/mast_controller/joint_trajectory',1)
        state_qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.stop_state=self.create_publisher(Bool,'/control/emergency_stopped',state_qos)
        self.create_subscription(Twist,'/teleop/cmd_vel',self.receive,1)
        self.create_subscription(Bool,'/emergency_stop',self.emergency,1)
        self.create_subscription(JointState,'/joint_states',self.joint_state,10)
        self.create_service(Trigger,'/reset_emergency_stop',self.reset)
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.stop_state.publish(Bool(data=False))

    def receive(self,msg):
        if self.stopped:return
        self.request=Twist()
        if not (math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z)):
            self.last_input=0.0
            return
        v=self.get_parameter('max_linear').value;w=self.get_parameter('max_angular').value
        self.request.linear.x=max(-v,min(v,msg.linear.x))
        self.request.angular.z=max(-w,min(w,msg.angular.z))
        self.last_input=time.monotonic()

    def joint_state(self,msg):
        self.joints.update(zip(msg.name,msg.position))

    def emergency(self,msg):
        # A false topic message cannot accidentally release a latched stop.
        if msg.data:
            self.stopped=True;self.request=Twist();self.last_input=0.0;self.hold_sent=False
            self.stop_state.publish(Bool(data=True));self.tick()

    def reset(self,request,response):
        self.stopped=False;self.last_input=0.0;self.request=Twist();self.hold_sent=False
        self.stop_state.publish(Bool(data=False))
        response.success=True;response.message='Stop reset. A new motion command is required.'
        return response

    def tick(self):
        valid=not self.stopped and time.monotonic()-self.last_input<self.get_parameter('command_timeout').value
        self.output.publish(self.request if valid else Twist())
        if self.stopped and not self.hold_sent and all(j in self.joints for j in MAST_JOINTS):
            trajectory=JointTrajectory(joint_names=MAST_JOINTS)
            point=JointTrajectoryPoint(positions=[self.joints[j] for j in MAST_JOINTS])
            point.time_from_start.nanosec=100000000
            trajectory.points=[point];self.hold_output.publish(trajectory);self.hold_sent=True

def main():
    rclpy.init();node=CommandGuard()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():node.output.publish(Twist())
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
