"""Terminal teleoperation. Key-repeat refreshes the command; silence stops motion."""
import select
import os
import sys
import termios
import time
import tty
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

def main():
    if not sys.stdin.isatty():raise SystemExit('Open this command in an interactive Ubuntu terminal.')
    rclpy.init();node=rclpy.create_node('keyboard_teleop')
    pub=node.create_publisher(Twist,'/teleop/cmd_vel',1)
    emergency=node.create_publisher(Bool,'/emergency_stop',1)
    takeover=node.create_publisher(Bool,'/teleop/takeover',1)
    reset=node.create_client(Trigger,'/reset_emergency_stop')
    print('W/S: forward/back | A/D: turn | Space: stop | X: emergency stop | C: reset | Esc: exit',flush=True)
    print('Hold/repeat movement keys. Key silence stops the base; joints use the separate joints command.',flush=True)
    settings=termios.tcgetattr(sys.stdin);request=Twist();last_key=0.0
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=0)
            if select.select([sys.stdin],[],[],.05)[0]:
                # Read the terminal fd directly: TextIO buffering can hide a
                # second queued key from select (e.g. Space followed by C).
                key=os.read(sys.stdin.fileno(),1).decode('ascii',errors='ignore').lower();request=Twist();last_key=time.monotonic()
                # Explicit key events let autonomous control distinguish stop /
                # takeover from the harmless idle zero stream of this keyboard.
                if key in ('w','s','a','d',' ','x','\x1b','\x03'):
                    takeover.publish(Bool(data=True))
                if key in ('\x1b','\x03'):break
                if key=='w':request.linear.x=.18
                elif key=='s':request.linear.x=-.18
                elif key=='a':request.angular.z=.5
                elif key=='d':request.angular.z=-.5
                elif key=='x':emergency.publish(Bool(data=True))
                elif key=='c' and reset.service_is_ready():reset.call_async(Trigger.Request())
            pub.publish(request if time.monotonic()-last_key<.25 else Twist())
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin,termios.TCSADRAIN,settings)
        if rclpy.ok():pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
