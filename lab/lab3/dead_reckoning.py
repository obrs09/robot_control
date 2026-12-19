import math, os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import matplotlib.pyplot as plt
import numpy as np
import time
# colcon build --symlink-install
# ros2 run my_package dead_reckoning --ros-args -p k_rho:=0.5 -p k_alpha:=1.5 -p k_beta:=-0.5 -p v_max:=0.22 -p w_max:=3.0
# to stop:
# ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
# check odometry frequency:
# ros2 topic echo /odom
# ros2 topic info /cmd_vel --verbose
# ros2 topic echo /odom --once
# ros2 topic hz /odom
# os.mkdir('./Figure2')
# os.mkdir('./Figure3')

def quat_to_yaw(quat):
    sin_y_cos_p = 2.0 * (quat.w * quat.z + quat.x * quat.y)
    cos_y_cos_p = 1.0 - 2.0 *(quat.y * quat.y + quat.z * quat.z)
    return math.atan2(sin_y_cos_p, cos_y_cos_p)

def angle_diff(a, b):
    d = abs(a - b)
    if d > math.pi:
        d = 2 * math.pi - d
    # while d > math.pi:
    #     d -= 2.0 * math.pi
    # while d < -math.pi:
    #     d == 2.0 * math.pi
    return d 

def dist(x1, y1, x2, y2):
    return math.hypot(x2 - x1, y2 - y1)

def map_angle_to_p(angle, p=math.pi):
    # map angle from -p to p
    return (angle + p) % (2 * p) - p



class DeadReckoning(Node):
    def __init__(self):
        super().__init__('dead_reckoning')
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_theta = 0.0

        self.have_odom = False
        self.last_odom_time = None

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.p = math.pi # map theta from -pi to pi  or -pi/2 to pi/2
        self.Goal_1 = [(0.0, 0.0, 0.0),
                     ( 1.0,  0.5,  90.0),
                     (-1.0,  0.5, 180.0),
                     (-1.0, -0.5, 270.0),
                     ( 1.0, -0.5,   0.0)]
        self.Goal_2 = [(0.0, 0.0, 0.0),
                     (0.0, 5.0, 0.0),
                     (0.0, 0.0, 0.0),
                     (4.0, 4.0, 0.0),
                     (0.0, 0.0, 0.0),
                     (5.0, 0.0, 0.0),
                     (0.0, 0.0, 0.0),
                     (4.0, -4.0, 0.0),
                     (0.0, 0.0, 0.0),
                     (0.0, -5.0, 180.0),
                     (0.0, 0.0, 0.0),
                     (-4.0, -4.0, 180.0),
                     (0.0, 0.0, 0.0),
                     (-5.0, 0.0, 180.0),
                     (0.0, 0.0, 0.0),
                     (-4.0, 4.0, 180.0)]

        

        self.position_x_trace = []
        self.position_y_trace = []
        self.angle_trace = []
        self.rho_trace = []
        self.alpha_trace = []
        self.beta_trace = []
        self.v_trace = []
        self.w_trace = []
        self.idx_trace = []


        self.declare_parameter('k_rho', 0.4)
        self.declare_parameter('k_alpha', 1.5)
        self.declare_parameter('k_beta', -0.5)
        self.declare_parameter('v_max', 0.08)
        self.declare_parameter('w_max', 0.6)
        self.declare_parameter('Figure', 2)
        # self.declare_parameter('turn_left', True)

        self.k_rho = float(self.get_parameter('k_rho').value)
        self.k_alpha = float(self.get_parameter('k_alpha').value)
        self.k_beta = float(self.get_parameter('k_beta').value)
        self.v_max = float(self.get_parameter('v_max').value)
        self.w_max = float(self.get_parameter('w_max').value)
        self.Figure = int(self.get_parameter('Figure').value)
        # self.num_loops = int(self.get_parameter('num_loops').value)
        # self.turn_sign = 1.0 if self.get_parameter('n_sides').value else -1.0
        # self.rotate_angle = 2.0 * math.pi / self.n_sides
        
        if self.Figure == 2:
            self.Goal = self.Goal_1
        elif self.Figure == 3:
            self.Goal = self.Goal_2
        # self.Goal = self.Goal_1 if self.Figure == 2 else self.Goal_2

        #init
        # self.state = 'WAIT_ODOM'
        # self.current_side = 0
        # self.current_loop = 0
        # self.have_odom = False
        # self.x = 0.0
        # self.y = 0.0
        # self.theta = 0.0 #same as yaw


        self.rho = 0.0
        self.beta = 0.0
        self.alpha = 0.0

        self.timer = self.create_timer(0.05, self.control)
        self.current_goal_index = 0
        # self.get_logger().info()

    # def get_goal(self):
    #     Goal = [(self.current_x +1.0, self.current_y + 0.5,  90.0),
    #             (self.current_x -1.0, self.current_y + 0.5, 180.0),
    #             (self.current_x -1.0, self.current_y -0.5, 270.0),
    #             (self.current_x +1.0, self.current_y -0.5,   0.0)]
        # return Goal
    def odom_cb(self, msg: Odometry):
        first_message = not self.have_odom

        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_theta = quat_to_yaw(msg.pose.pose.orientation)

        self.last_odom_time = time.monotonic()
        self.have_odom = True

        if first_message:
            self.get_logger().info(
                f"get first odom: "
                f"x={self.current_x:.4f}, "
                f"y={self.current_y:.4f}, "
                f"theta={math.degrees(self.current_theta):.1f} deg"
        )

    def stop(self):
        self.pub.publish(Twist())
        

    # def mark_forward_start(self):
    #     self.start_x = self.x
    #     self.start_y = self.y

    # def mark_turn_start(self):
    #     self.start_yaw = self.yaw

    def control(self):
        if not self.have_odom:
            self.stop()
            return

        if time.monotonic() - self.last_odom_time > 0.5:
            self.stop()
            return
        cmd = Twist()
        print(self.Goal)
        # Goal = self.get_goal()
        
        if self.current_goal_index >= len(self.Goal):
            print('finish')
            self.stop()
            self.pub.publish(cmd)
            self.position_x_trace = np.array(self.position_x_trace)
            self.position_y_trace = np.array(self.position_y_trace)
            self.angle_trace = np.array(self.angle_trace)
            self.rho_trace = np.array(self.rho_trace)
            self.alpha_trace = np.array(self.alpha_trace)
            self.beta_trace = np.array(self.beta_trace)
            self.v_trace = np.array(self.v_trace)
            self.w_trace = np.array(self.w_trace)
            self.idx_trace = np.array(self.idx_trace)
            data = [self.position_x_trace, self.position_y_trace, self.angle_trace, self.rho_trace, self.alpha_trace, self.beta_trace, self.v_trace, self.w_trace, self.idx_trace]
            data = np.array(data,dtype=object)
            np.save(f'./Figure{self.Figure}/k_rho_{self.k_rho}_k_beta_{self.k_beta}_k_alpha_{self.k_alpha}_data_{time.time()}.npy', data)
            # plt.plot(self.position_x_trace, self.position_y_trace)
            # plt.show()
            # np.save('position.npy', position_trace)
            # np.save('angle.npy', angle_trace)
            # np.save('t_k.npy', t
            quit()
            return
        
        x_goal, y_goal, theta_goal_deg = self.Goal[self.current_goal_index]
        theta_goal = math.radians(theta_goal_deg)

        dx = x_goal - self.current_x
        dy = y_goal - self.current_y
        rho = math.hypot(dx, dy)

        print(f'x={self.current_x:.4f}, y={self.current_y:.4f}, theta={self.current_theta:.4f}')
        print(f'dx={dx:.4f}, dy={dy:.4f}, rho={rho:.4f}')
        print(self.current_goal_index, self.Goal[self.current_goal_index])
        # tmp = math.atan2(dy, dx)
        # print(tmp)
        # print(angle_diff(tmp, self.current_theta))
        alpha = map_angle_to_p(math.atan2(dy, dx) - self.current_theta, self.p)
        
        beta = map_angle_to_p(theta_goal - self.current_theta - alpha, self.p)
        # beta = - self.current_theta - alpha
        # beta = 0
        v_k = self.k_rho * rho
        w_k = self.k_alpha * alpha + self.k_beta * beta

        v_k = max(-self.v_max, min(self.v_max, v_k))
        w_k = max(-self.w_max, min(self.w_max, w_k))

        if (abs(rho) < 0.05) and (abs(map_angle_to_p(theta_goal - self.current_theta, self.p)) < 0.05) :
            self.current_goal_index += 1
            self.pub.publish(cmd)
            return

        self.position_x_trace.append(self.current_x)
        self.position_y_trace.append(self.current_y)
        self.angle_trace.append(self.current_theta)
        self.rho_trace.append(rho)
        self.beta_trace.append(beta)
        self.alpha_trace.append(alpha)
        self.v_trace.append(v_k)
        self.w_trace.append(w_k)
        self.idx_trace.append(self.current_goal_index)



        cmd.linear.x = v_k
        cmd.angular.z = w_k
        print(v_k, w_k)
        self.pub.publish(cmd)

        # if self.state == 'WAIT_ODOM':
        #     if self.have_odom:
        #         self.mark_forward_start()
        #         self.state = 'FORWARD'
        #         # self.get_logger()
        #     self.pub.publish(cmd)
        #     return

        # if self.state == 'FORWARD':
        #     traveled = dist(self.start_x, self.start_y, self.x, self.y)
        #     # remain = self.side_len - traveled
        #     # if remain > 0:
        #     if traveled <= self.side_len:
        #         cmd.linear.x = self.v
        #         cmd.angular.z = 0.0
        #     else:
        #         self.stop()
                
        #         self.mark_turn_start()
        #         self.state = 'TURN'
        #         # self.get_logger()
        #     self.pub.publish(cmd)
        #     return

        # if self.state == 'TURN':
        #     turned = abs(angle_diff(self.yaw, self.start_yaw))
        #     # remain = self.rotate_angle - turned
        #     # if remain > 0.0:
        #     if turned <= self.rotate_angle:
        #         cmd.angular.z = self.turn_sign * self.w
        #     else:
        #         self.stop()
        #         self.current_side += 1
        #         if self.current_side >= self.n_sides:
        #             self.current_side = 0
        #             self.current_loop += 1
        #             # self.get_logger()
        #             if self.current_loop >= self.num_loops:
        #                 self.state = 'DONE'
        #                 # self.get_logger()
        #                 # self.yaw = 0.0
        #                 self.pub.publish(cmd)
        #                 return
        #         self.mark_forward_start()
        #         self.state = 'FORWARD'
        #     self.pub.publish(cmd)
        #     return

        # self.stop()

def main(args=None):
    rclpy.init(args=args)
    node = DeadReckoning()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.stop()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()