"""Move only the participant in Gazebo. Once started, the stimulus runs on the simulation clock."""
import json
import signal
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy,QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64,String
from std_srvs.srv import Trigger
from .walk import CHANNELS,DURATION,leg_angle,path


class WalkingFixture(Node):
    def __init__(self):
        super().__init__('walking_person_fixture')
        self.case=self.declare_parameter('route','straight').value
        self.auto=self.declare_parameter('auto_walk',True).value
        if self.case not in DURATION: raise ValueError('route must be straight or turn')
        self.outputs={k:self.create_publisher(Float64,'/person_fixture/'+k,1) for k in (*CHANNELS,'turn_rate')}
        self.start_ns=None
        self.ready_since=None
        self.elapsed=0.
        self.phase='waiting'
        retained=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if self.auto:
            self.create_subscription(String,'/person/course',self.robot_ready,retained)
        self.status=self.create_publisher(String,'/person_fixture/walk_status',retained)
        self.create_service(Trigger,'/person_fixture/start_walk',self.start)
        self.create_timer(.04,self.tick)

    def robot_ready(self,msg):
        if self.phase!='waiting': return
        ready=json.loads(msg.data)['ready']
        if not ready: self.ready_since=None
        elif self.ready_since is None: self.ready_since=self.get_clock().now().nanoseconds

    def begin(self,now):
        if self.phase!='waiting' or not all(p.get_subscription_count() for p in self.outputs.values()):
            return False
        self.phase='walking'; self.start_ns=now
        return True

    def start(self,request,response):
        response.success=self.begin(self.get_clock().now().nanoseconds)
        response.message='walking' if response.success else 'already started or waiting for fixture bridges'
        return response

    def command(self,elapsed):
        _,v=path(self.case,elapsed)
        leg=leg_angle(self.case,elapsed)
        for key,value in zip(('walk_x','walk_y','turn_rate','left_hip','right_hip'),[*v,leg,-leg]):
            self.outputs[key].publish(Float64(data=float(value)))

    def tick(self):
        now=self.get_clock().now().nanoseconds
        if self.auto and self.ready_since is not None and now-self.ready_since>=1_500_000_000:
            self.begin(now)
        if self.phase=='walking':
            self.elapsed=(now-self.start_ns)/1e9
            if self.elapsed<0 or self.elapsed>=DURATION[self.case]:
                self.phase='complete'
            self.command(self.elapsed if self.phase=='walking' else DURATION[self.case])
        self.status.publish(String(data=json.dumps(dict(case=self.case,phase=self.phase,start_ns=self.start_ns,stamp_ns=now))))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=WalkingFixture()
    stopping=False
    def stop(*_):
        nonlocal stopping
        stopping=True
    for sig in (signal.SIGINT,signal.SIGTERM): signal.signal(sig,stop)
    try:
        while rclpy.ok() and not stopping: rclpy.spin_once(node,timeout_sec=.1)
    finally:
        if rclpy.ok(): node.command(DURATION[node.case])
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': main()
