"""Lab 5 A-B-C-D-E route controller, adapted from Lab 3 feedback idea.

Route defined in world frame whose origin is robot pose A, x forward, y left.
Drive each straight segment first, rotate 90 degrees right at B/C/D.
Tag 1 provides camera position on B-C; tag 2 on C-D. After a tag
observation, wheel odometry propagates the most recent vision correction.
The same route manager publishes commands to two priority-mux inputs:
  /vision_feedback/cmd_vel (only when the expected tag has been seen recently)
  /feedback/cmd_vel        (wheel-odom fallback)
Only the existing vel_mux node is allowed to publish /cmd_vel.

Safety: enable_motion and geometry_verified and tag_map_verified must all
be true before this node publishes commands to either mux input.
"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Int32, String

from my_package.lab5_math import (
    normalize_angle, yaw_from_quaternion, planar, planar_inverse, xytheta,
)


# (destination label, world x, world y, yaw after turn, expected vision tag on leg)
# A=(0,0,0) -> B=(0.8,0,-90) -> C=(0.8,-1.8,-180)
# -> D=(-2,-1.8,+90) -> E=(-2,-0.8,+90).
LEGS = [
    ('B', 0.8, 0.0, -math.pi/2, -1),
    ('C', 0.8, -1.8, -math.pi, 1),
    ('D', -2.0, -1.8, math.pi/2, 2),
    ('E', -2.0, -0.8, math.pi/2, -1),
]


class Lab5RouteController(Node):
    def __init__(self):
        super().__init__('lab5_route_controller')
        defaults = {
            'world_frame': 'lab5_world',
            'enable_motion': False,
            'geometry_verified': False,
            'tag_map_verified': False,
            'require_tag_seen_before_goal': True,
            'odom_timeout_s': 0.5,
            'vision_timeout_s': 0.40,
            'max_vision_position_jump_m': 0.40,
            'max_vision_yaw_jump_rad': 0.45,
            'linear_gain': 0.7,
            'heading_gain': 1.8,
            'beta_gain': -0.5,
            'turn_gain': 1.3,
            'max_linear_speed': 0.13,
            'max_angular_speed': 0.40,
            'position_tolerance_m': 0.05,
            'angle_tolerance_rad': 0.07,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p=lambda name:self.get_parameter(name).value
        self.world_frame=str(p('world_frame'))
        self.enable_motion=bool(p('enable_motion'))
        self.geometry_verified=bool(p('geometry_verified'))
        self.tag_map_verified=bool(p('tag_map_verified'))
        self.authorized=self.enable_motion and self.geometry_verified and self.tag_map_verified
        self.require_tag=bool(p('require_tag_seen_before_goal'))
        self.odom_timeout=float(p('odom_timeout_s'))
        self.vision_timeout=float(p('vision_timeout_s'))
        self.max_position_jump=float(p('max_vision_position_jump_m'))
        self.max_yaw_jump=float(p('max_vision_yaw_jump_rad'))
        self.k_rho=float(p('linear_gain'))
        self.k_heading=float(p('heading_gain'))
        self.k_beta=float(p('beta_gain'))
        self.k_turn=float(p('turn_gain'))
        self.max_v=abs(float(p('max_linear_speed')))
        self.max_w=abs(float(p('max_angular_speed')))
        self.pos_tol=float(p('position_tolerance_m'))
        self.angle_tol=float(p('angle_tolerance_rad'))

        self.odom=None
        self.last_odom_time=None
        self.T_O_odom=None
        self.visions={1:None, 2:None}  # id -> (pose, tf stamp in ns, arrival monotonic)
        self.used_stamps={1:None,2:None}
        self.last_vision_update=None
        self.seen_tag_this_leg=False
        self.leg_index=0
        self.phase='DRIVE'
        self.last_report=None
        self.warned_at=0.0

        self.pub_odom=self.create_publisher(Twist, '/feedback/cmd_vel', 10)
        self.pub_vision=self.create_publisher(Twist, '/vision_feedback/cmd_vel', 10)
        self.pub_debug=self.create_publisher(Twist, '/lab5/debug_cmd_vel', 10)
        self.pub_state=self.create_publisher(String, '/lab5/route_state', 10)
        self.pub_pose=self.create_publisher(PoseStamped, '/lab5/current_pose', 10)
        self.pub_goal=self.create_publisher(PoseStamped, '/lab5/goal_pose', 10)
        self.pub_path=self.create_publisher(Path, '/lab5/trajectory', 10)
        self.path=Path()
        self.path.header.frame_id=self.world_frame
        self.last_path_pose=None
        self.pub_source=self.create_publisher(String, '/lab5/pose_source', 10)
        self.pub_expected=self.create_publisher(Int32, '/lab5/expected_tag_id', 10)
        self.pub_active=self.create_publisher(Bool, '/lab5/route_active', 10)
        self.sub_odom=self.create_subscription(Odometry,'/odom',self.odom_callback,10)
        self.sub_tag1=self.create_subscription(PoseStamped,'/vision/tag1/pose',
                                               lambda msg:self.vision_callback(1,msg),10)
        self.sub_tag2=self.create_subscription(PoseStamped,'/vision/tag2/pose',
                                               lambda msg:self.vision_callback(2,msg),10)
        self.timer=self.create_timer(0.1,self.tick)
        if not self.authorized:
            self.get_logger().warn('DRY RUN (no mux command): enable_motion, geometry_verified AND tag_map_verified all required for driving.')
        self.get_logger().info('Planned route: A -> B (0.8m,right) -> C (1.8m,right,tag1) -> D (2.8m,right,tag2) -> E (1.0m,stop)')

    def odom_callback(self,msg):
        q=msg.pose.pose.orientation
        yaw=yaw_from_quaternion([q.x,q.y,q.z,q.w])
        pose=msg.pose.pose.position
        self.odom=planar(float(pose.x),float(pose.y),yaw)
        self.last_odom_time=time.monotonic()
        if self.T_O_odom is None:
            # Align world A=(0,0,0) to the starting wheel odometry frame.
            self.T_O_odom=planar_inverse(self.odom)
            self.get_logger().info('World origin A aligned to first /odom pose.')

    def vision_callback(self,tag_id,msg):
        if msg.header.frame_id != self.world_frame:
            return
        stamp_ns=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        q=msg.pose.orientation
        try:
            yaw=yaw_from_quaternion([q.x,q.y,q.z,q.w])
        except ValueError:
            return
        m=planar(msg.pose.position.x,msg.pose.position.y,yaw)
        self.visions[tag_id]=(m,stamp_ns,time.monotonic())

    def publish(self,cmd,source):
        # Always show intended command for testing; only route to mux when verified.
        self.pub_debug.publish(cmd)
        if not self.authorized:
            return
        if source=='VISION':
            self.pub_vision.publish(cmd)
        else:
            self.pub_odom.publish(cmd)

    def get_pose(self,expected_tag):
        # Propagate odom through latest world-odom alignment.
        fallback=self.T_O_odom @ self.odom
        if expected_tag not in (1,2):
            return fallback,'ODOM'
        data=self.visions[expected_tag]
        if data is None:
            return fallback,'ODOM'
        vision, stamp, arrival = data
        if time.monotonic()-arrival > self.vision_timeout:
            return fallback,'ODOM'
        # Reject stale TF stamp even if a latched ROS publisher repeats it.
        now_ns=self.get_clock().now().nanoseconds
        age=(now_ns-stamp)/1e9
        if stamp <= 0 or age < -0.1 or age > self.vision_timeout:
            return fallback,'ODOM'
        if stamp != self.used_stamps[expected_tag]:
            ex,ey,eyaw=xytheta(fallback)
            vx,vy,vyaw=xytheta(vision)
            delta=math.hypot(ex-vx,ey-vy)
            dyaw=abs(normalize_angle(vyaw-eyaw))
            if delta>self.max_position_jump or dyaw>self.max_yaw_jump:
                if time.monotonic()-self.warned_at>2.0:
                    self.get_logger().warn('Rejected tag %d: disagreement position=%.3fm angle=%.1fdeg; verify tag map/extrinsic' % (expected_tag,delta,math.degrees(dyaw)))
                    self.warned_at=time.monotonic()
                return fallback,'ODOM'
            self.T_O_odom=vision @ planar_inverse(self.odom)
            self.used_stamps[expected_tag]=stamp
            self.last_vision_update=time.monotonic()
            self.seen_tag_this_leg=True
            return vision,'VISION'
        # A valid recently seen tag corrected the odom anchor; continue smoothly.
        if self.last_vision_update is not None and time.monotonic()-self.last_vision_update < self.vision_timeout:
            return self.T_O_odom @ self.odom,'VISION'
        return self.T_O_odom @ self.odom,'ODOM'

    def publish_pose_and_goal(self,pose,gx,gy,gyaw):
        x,y,yaw=xytheta(pose)
        now=self.get_clock().now().to_msg()
        current=PoseStamped()
        current.header.frame_id=self.world_frame
        current.header.stamp=now
        current.pose.position.x=x
        current.pose.position.y=y
        current.pose.orientation.z=math.sin(yaw/2.0)
        current.pose.orientation.w=math.cos(yaw/2.0)
        self.pub_pose.publish(current)
        if (self.last_path_pose is None or
            math.hypot(x-self.last_path_pose[0],y-self.last_path_pose[1])>0.02 or
            abs(normalize_angle(yaw-self.last_path_pose[2]))>0.06):
            self.path.poses.append(current)
            self.path.poses=self.path.poses[-2000:]
            self.last_path_pose=(x,y,yaw)
        self.path.header.stamp=now
        self.pub_path.publish(self.path)
        goal=PoseStamped()
        goal.header.frame_id=self.world_frame
        goal.header.stamp=now
        goal.pose.position.x=float(gx)
        goal.pose.position.y=float(gy)
        goal.pose.orientation.z=math.sin(gyaw/2)
        goal.pose.orientation.w=math.cos(gyaw/2)
        self.pub_goal.publish(goal)

    @staticmethod
    def clamp(x,limit):
        return max(-limit,min(limit,x))

    def tick(self):
        # Motion authority heartbeat: the safe mux must never move after E,
        # during lost odometry, or while waiting for a missing required tag.
        if self.leg_index >= len(LEGS):
            self.pub_active.publish(Bool(data=False))
            self.pub_state.publish(String(data='COMPLETE: E reached'))
            self.pub_expected.publish(Int32(data=-1))
            self.pub_source.publish(String(data='STOP'))
            self.publish(Twist(),'ODOM')
            return
        name,gx,gy,goal_yaw,expected_tag=LEGS[self.leg_index]
        # During the DRIVE and TURN of each leg, only the corresponding tag is used.
        self.pub_expected.publish(Int32(data=expected_tag))
        state='%s %s (tag %s)' % (name,self.phase,expected_tag if expected_tag>0 else 'none')
        self.pub_state.publish(String(data=state))
        if state!=self.last_report:
            self.get_logger().info('Route state: '+state)
            self.last_report=state

        if self.odom is None or self.last_odom_time is None or time.monotonic()-self.last_odom_time>self.odom_timeout:
            self.pub_active.publish(Bool(data=False))
            self.pub_source.publish(String(data='STOP: missing/stale /odom'))
            self.publish(Twist(),'ODOM')
            return

        # Heartbeat true only after odom health verified, while route is active.
        self.pub_active.publish(Bool(data=self.authorized))
        pose,source=self.get_pose(expected_tag)
        self.pub_source.publish(String(data=source))
        x,y,yaw=xytheta(pose)
        self.publish_pose_and_goal(pose,gx,gy,goal_yaw)
        cmd=Twist()
        if self.phase=='DRIVE':
            # Lab 3-style robot-to-goal transform and polar errors.
            # The DRIVE goal's yaw is along the straight leg; the 90-degree
            # right turn is intentionally delayed until AFTER position reached.
            drive_yaw=[0.0,-math.pi/2,-math.pi,math.pi/2][self.leg_index]
            T_error=planar_inverse(pose) @ planar(gx,gy,drive_yaw)
            dx_body=float(T_error[0,2]); dy_body=float(T_error[1,2])
            rho=math.hypot(dx_body,dy_body)
            if rho<self.pos_tol:
                if expected_tag>0 and self.require_tag and not self.seen_tag_this_leg:
                    self.pub_active.publish(Bool(data=False))
                    self.pub_source.publish(String(data='WAIT: need AprilTag %d before goal %s' % (expected_tag,name)))
                    self.publish(Twist(),'ODOM')
                    return
                if self.leg_index==len(LEGS)-1:
                    self.pub_active.publish(Bool(data=False))
                    self.phase='DONE'
                    self.leg_index=len(LEGS)
                    self.get_logger().info('FINAL POSITION E REACHED: stopped.')
                    self.publish(Twist(),'ODOM')
                    return
                self.phase='TURN'
                self.get_logger().info('Reached %s position (%.3fm error); turn RIGHT 90 degrees.' % (name,rho))
                self.publish(Twist(),'ODOM')
                return
            alpha=normalize_angle(math.atan2(dy_body,dx_body))
            theta_error=math.atan2(T_error[1,0],T_error[0,0])
            beta=normalize_angle(theta_error-alpha)
            if abs(alpha)>0.60:
                # Same turn-first behavior as Lab 3.
                cmd.angular.z=self.clamp(self.k_heading*alpha,self.max_w)
            else:
                cmd.linear.x=min(self.max_v,max(0.035,self.k_rho*rho))
                cmd.angular.z=self.clamp(self.k_heading*alpha+self.k_beta*beta,self.max_w)
        elif self.phase=='TURN':
            e=normalize_angle(goal_yaw-yaw)
            if abs(e)<self.angle_tol:
                self.publish(Twist(),'ODOM')
                self.get_logger().info('Goal %d reached: %s (right turn complete)' % (self.leg_index+1,name))
                self.leg_index+=1
                self.seen_tag_this_leg=False
                self.phase='DRIVE'
                return
            cmd.angular.z=self.clamp(self.k_turn*e,self.max_w)
            if abs(cmd.angular.z)<0.12:
                cmd.angular.z=math.copysign(0.12,e)
        self.publish(cmd,source)


def main(args=None):
    rclpy.init(args=args)
    node=Lab5RouteController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.authorized:
            node.pub_odom.publish(Twist())
            node.pub_vision.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
