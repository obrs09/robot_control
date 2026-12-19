"""Lab 5 safety-gated version of the user's Lab 4 VelocityMux.

The underlying unchanged my_package.vel_mux.VelocityMux implements priority
arbitration, heartbeat checking, speed limits and publishing to /cmd_vel.
This class adds a required 'authorized motion' gate to block ANY output from
all sources (including obstacle avoidance) until three safety booleans are set.
"""
import rclpy
import signal
import time
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from lab7_competition.vel_mux import VelocityMux


class Lab5SafeMux(VelocityMux):
    motion_flags = ('enable_motion', 'geometry_verified', 'tag_map_verified')
    active_topic = '/lab5/route_active'

    def __init__(self):
        super().__init__()
        for flag in self.motion_flags:
            self.declare_parameter(flag, False)
        self.authorized = all(bool(self.get_parameter(k).value) for k in self.motion_flags)
        self.route_active=False
        self.route_active_seen=None
        self.route_sub=self.create_subscription(Bool, self.active_topic, self.on_route_active, 10)
        if self.authorized:
            self.get_logger().warn('LAB5 MOTION ARMED. Check safety stop and bumper sensors before running.')
        else:
            self.get_logger().warn('LAB5 SAFE MUX: DISARMED, publishing ZERO Twist only.')

    def on_route_active(self,msg):
        self.route_active=bool(msg.data)
        self.route_active_seen=time.monotonic()

    def tick(self):
        ready=(self.route_active and self.route_active_seen is not None and
               time.monotonic()-self.route_active_seen < 0.4)
        if not getattr(self, 'authorized', False) or not ready:
            self.pub.publish(Twist())
            return
        super().tick()


class TagTurnMux(Lab5SafeMux):
    # This route builds its own map. The runner validates its camera transform
    # and renews this separate lease only while its odometry and run are live.
    motion_flags = ('enable_motion',)
    active_topic = '/lab7/drive_enabled'


def spin_mux(mux_type, args):
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    stopped=False
    def stop(_signum,_frame):
        nonlocal stopped
        stopped=True
    handlers={sig:signal.signal(sig,stop) for sig in (signal.SIGINT,signal.SIGTERM)}
    node=mux_type()
    try:
        while rclpy.ok() and not stopped:
            rclpy.spin_once(node,timeout_sec=.05)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig,previous in handlers.items():
            signal.signal(sig,previous)


def main(args=None):
    spin_mux(Lab5SafeMux, args)


def tag_turn_main(args=None):
    spin_mux(TagTurnMux, args)

if __name__=='__main__':
    main()
