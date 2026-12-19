#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def quat_to_yaw(quat):
    sin_y_cos_p = 2.0 * (quat.w * quat.z + quat.x * quat.y)
    cos_y_cos_p = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z)
    return math.atan2(sin_y_cos_p, cos_y_cos_p)


def angle_diff(a, b):
    d = abs(a - b)
    if d > math.pi:
        d = 2.0 * math.pi - d
    # while d > math.pi:
    #     d -= 2.0 * math.pi
    # while d < -math.pi:
    #     d += 2.0 * math.pi
    return d


def dist(x1, y1, x2, y2):
    return math.hypot(x2 - x1, y2 - y1)


class DrawPolygon(Node):
    def __init__(self):
        super().__init__('draw_polygon')

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)

        self.declare_parameter('n_sides', 5)          
        self.declare_parameter('side_length', 0.5)    
        self.declare_parameter('linear_speed', 0.15)  
        self.declare_parameter('angular_speed', 0.4)  
        self.declare_parameter('loops', 1)            
        self.declare_parameter('turn_left', True)     

        self.n_sides = int(self.get_parameter('n_sides').value)
        self.side_length = float(self.get_parameter('side_length').value)
        self.v = float(self.get_parameter('linear_speed').value)
        self.w = float(self.get_parameter('angular_speed').value)
        self.loops = int(self.get_parameter('loops').value)
        self.turn_sign = 1.0 if self.get_parameter('turn_left').value else -1.0

        self.rotate_angle = 2.0 * math.pi / self.n_sides

        self.state = 'WAIT_ODOM'   # WAIT_ODOM -> FORWARD -> TURN -> DONE
        self.side_i = 0
        self.loop_i = 0

        self.have_odom = False
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0

        self.timer = self.create_timer(0.5, self.control) 
        # self.get_logger().info(
        #     f'Draw {self.n_sides}-gon, side={self.side_length} m, loops={self.loops}')

    def odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.have_odom = True

    def stop(self):
        self.pub.publish(Twist())

    def mark_forward_start(self):
        self.start_x = self.x
        self.start_y = self.y

    def mark_turn_start(self):
        self.start_yaw = self.yaw

    def control(self):
        cmd = Twist()

        if self.state == 'WAIT_ODOM':
            if self.have_odom:
                self.mark_forward_start()
                self.state = 'FORWARD'
                # self.get_logger().info('Got /odom, start first side')
            self.pub.publish(cmd)
            return

        if self.state == 'FORWARD':
            traveled = dist(self.start_x, self.start_y, self.x, self.y)
            # remain = self.side_length - traveled
            # if remain > 0.02:
            if traveled <= self.side_length:
                cmd.linear.x = self.v
                cmd.angular.z = 0.0
            else:
                self.stop()
                self.mark_turn_start()
                self.state = 'TURN'
                # self.get_logger().info(
                #     f'Side {self.side_i + 1} done, traveled={traveled:.3f} m, now turn')
            self.pub.publish(cmd)
            return

        if self.state == 'TURN':
            turned = abs(angle_diff(self.yaw, self.start_yaw))
            if turned <= self.rotate_angle:
            # remain = self.rotate_angle - turned
            # if remain > 0.03:
                cmd.angular.z = self.w
            else:
                self.stop()
                self.side_i += 1
                if self.side_i >= self.n_sides:
                    self.side_i = 0
                    self.loop_i += 1
                    # self.get_logger().info(f'Finished loop {self.loop_i}/{self.loops}')
                    if self.loop_i >= self.loops:
                        self.state = 'DONE'
                        cmd.linear.x = 0.0
                        cmd.angular.z = 0.0
                        # self.get_logger().info('All polygons done, stopping')
                        self.pub.publish(Twist())
                        return
                self.mark_forward_start()
                self.state = 'FORWARD'
            self.pub.publish(cmd)
            return

        # DONE
        self.stop()

    def destroy_node(self):
        self.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DrawPolygon()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()