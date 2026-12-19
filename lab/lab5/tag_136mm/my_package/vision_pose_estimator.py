"""Localize robot from fixed AprilTag 1/2 map poses and live camera->tag TF.

All poses use ^A T_B (pose of B expressed in A).
Must configure TRUE measured tag world poses and verified camera extrinsics.
Publishes separate topics /vision/tag1/pose and /vision/tag2/pose.
Never publishes movement commands.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener, TransformException
from my_package.lab5_math import matrix_from_pose, world_robot_from_tag, quaternion_from_matrix


class VisionPoseEstimator(Node):
    def __init__(self):
        super().__init__('vision_pose_estimator')
        self.declare_parameter('camera_frame', 'camera')
        self.declare_parameter('world_frame', 'lab5_world')
        self.declare_parameter('tag1_frame', '1')
        self.declare_parameter('tag2_frame', '2')
        self.declare_parameter('camera_extrinsic_verified', False)
        self.declare_parameter('tag_map_verified', False)
        self.declare_parameter('robot_camera_pose', [0.0,0.0,0.0,0.0,0.0,0.0,1.0])
        self.declare_parameter('tag1_world_pose', [0.0,0.0,0.0,0.0,0.0,0.0,1.0])
        self.declare_parameter('tag2_world_pose', [0.0,0.0,0.0,0.0,0.0,0.0,1.0])
        self.declare_parameter('max_tag_age_s', 0.35)
        p=lambda name:self.get_parameter(name).value
        self.camera_frame=str(p('camera_frame'))
        self.world_frame=str(p('world_frame'))
        self.tag_frames={1:str(p('tag1_frame')),2:str(p('tag2_frame'))}
        self.verified=bool(p('camera_extrinsic_verified')) and bool(p('tag_map_verified'))
        self.T_R_C=matrix_from_pose(p('robot_camera_pose'))
        self.T_O_M={i:matrix_from_pose(p('tag%d_world_pose' % i)) for i in (1,2)}
        self.max_age=float(p('max_tag_age_s'))
        self.pub={1:self.create_publisher(PoseStamped, '/vision/tag1/pose',10),
                  2:self.create_publisher(PoseStamped, '/vision/tag2/pose',10)}
        self.buffer=Buffer()
        self.listener=TransformListener(self.buffer, self)
        self.timer=self.create_timer(0.1,self.tick)
        if not self.verified:
            self.get_logger().warn('VISION DISABLED: verify camera extrinsic and measured tag map in YAML; keep both *_verified=false until checked.')
        else:
            self.get_logger().info('Vision pose estimator enabled; map frame=%s' % self.world_frame)

    def tick(self):
        if not self.verified:
            return
        now_ns=self.get_clock().now().nanoseconds
        for tag_id, child in self.tag_frames.items():
            try:
                tf=self.buffer.lookup_transform(self.camera_frame, child, Time())
            except TransformException:
                continue
            stamp_ns= int(tf.header.stamp.sec)*1000000000+int(tf.header.stamp.nanosec)
            age=(now_ns-stamp_ns)/1e9
            if stamp_ns <= 0 or age < -0.1 or age > self.max_age:
                continue
            t=tf.transform.translation
            q=tf.transform.rotation
            try:
                T_C_M=matrix_from_pose([t.x,t.y,t.z,q.x,q.y,q.z,q.w])
                T_O_R=world_robot_from_tag(self.T_O_M[tag_id], T_C_M, self.T_R_C)
            except ValueError as err:
                self.get_logger().warn('Invalid transform: %s' % err)
                continue
            msg=PoseStamped()
            msg.header.stamp=tf.header.stamp
            msg.header.frame_id=self.world_frame
            msg.pose.position.x=float(T_O_R[0,3])
            msg.pose.position.y=float(T_O_R[1,3])
            msg.pose.position.z=float(T_O_R[2,3])
            q=quaternion_from_matrix(T_O_R[:3,:3])
            msg.pose.orientation.x=float(q[0]); msg.pose.orientation.y=float(q[1])
            msg.pose.orientation.z=float(q[2]); msg.pose.orientation.w=float(q[3])
            self.pub[tag_id].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node=VisionPoseEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
