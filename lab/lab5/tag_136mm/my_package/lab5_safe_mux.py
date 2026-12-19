"""Lab 5 safety-gated version of the user's Lab 4 VelocityMux.

The underlying unchanged my_package.vel_mux.VelocityMux implements priority
arbitration, heartbeat checking, speed limits and publishing to /cmd_vel.
This class adds a required 'authorized motion' gate to block ANY output from
all sources (including obstacle avoidance) until three safety booleans are set.
"""
import rclpy
import time
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from my_package.vel_mux import VelocityMux


class Lab5SafeMux(VelocityMux):
    def __init__(self):
        super().__init__()
        self.declare_parameter('enable_motion', False)
        self.declare_parameter('geometry_verified', False)
        self.declare_parameter('tag_map_verified', False)
        self.authorized = all(bool(self.get_parameter(k).value) for k in
                              ('enable_motion','geometry_verified','tag_map_verified'))
        self.route_active=False
        self.route_active_seen=None
        self.route_sub=self.create_subscription(Bool, '/lab5/route_active', self.on_route_active, 10)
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


def main(args=None):
    rclpy.init(args=args)
    node=Lab5SafeMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
