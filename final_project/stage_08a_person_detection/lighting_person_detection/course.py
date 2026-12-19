"""Move the robot around a marked subject station. Detection never supplies a metric range."""
import json
import time
from pathlib import Path
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from lighting_memory_orbit.localizer import planar
from lighting_memory_orbit.path import Lap, reference_in_base
from lighting_navigation_interfaces.msg import ObstacleStatus
from lighting_tracking_interfaces.msg import TargetEstimate
from .config import EXPERIMENT


class Course(Node):
    reference_source = 'surveyed_framing_point'
    service_names = ('/person/start_orbit','/person/stop_orbit')

    def initial_center(self):
        geometry = Path(get_package_share_directory('lighting_description'))/'config/robot.yaml'
        height = EXPERIMENT['framing_height_m']-yaml.safe_load(geometry.read_text())['base_height']
        return np.array([*EXPERIMENT['center_xy'], height])

    def __init__(self, name='person_view_course'):
        super().__init__(name)
        self.center = self.initial_center()
        self.orbit_center = None
        self.pose = None
        self.stamp = -1
        self.arrival = self.nav_arrival = 0.
        self.stopped = True
        self.nav = None
        self.phase = 'idle'
        self.reason = ''
        self.lap = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ref = self.create_publisher(TargetEstimate, '/orbit360/reference', qos)
        self.status = self.create_publisher(String, '/person/course', qos)
        self.velocity = self.create_publisher(Twist, '/base/selected_cmd_vel', 1)
        self.create_subscription(PoseStamped, '/orbit360/map_pose', self.on_pose, 10)
        self.create_subscription(ObstacleStatus, '/navigation/status', self.on_nav, qos)
        self.create_subscription(Bool, '/control/emergency_stopped', lambda m: setattr(self,'stopped',m.data), qos)
        self.create_service(Trigger, self.service_names[0], self.start)
        self.create_service(Trigger, self.service_names[1], self.stop)
        self.create_timer(.04, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_pose(self, m):
        if m.header.frame_id == 'orbit_map':
            self.pose = planar(m.pose.position, m.pose.orientation)
            self.stamp = Time.from_msg(m.header.stamp).nanoseconds
            self.arrival = time.monotonic()

    def on_nav(self,m):
        self.nav = m
        self.nav_arrival = time.monotonic()

    def ready(self, now):
        return (not self.stopped and self.pose is not None and -.04 <= (now-self.stamp)/1e9 <= .30
                and time.monotonic()-self.arrival < .45 and self.nav is not None
                and self.nav.motion_permitted and time.monotonic()-self.nav_arrival < .50)

    def start(self, request, response):
        if self.phase not in ('idle','complete','stopped') or not self.ready(self.get_clock().now().nanoseconds):
            response.message = 'course active or waiting for room localization and LiDAR'
            return response
        self.lap = Lap(EXPERIMENT['radius_m'], EXPERIMENT['speed_mps'], 1)
        self.orbit_center = self.center.copy()
        self.phase, self.reason = self.lap.phase, ''
        response.success, response.message = True, 'started'
        return response

    def stop(self, request, response):
        self.phase, self.reason = 'stopped', 'requested'
        self.velocity.publish(Twist())
        response.success = True
        return response

    def tick(self):
        now = self.get_clock().now().nanoseconds
        ref = TargetEstimate()
        ref.header.frame_id = 'base_link'
        ref.header.stamp = Time(nanoseconds=max(0,self.stamp)).to_msg()
        ref.pose.orientation.w = 1.
        ref.tag_id = 0  # compatibility with the 7C pointing interface; no tag is in this scene
        ref.valid = self.ready(now)
        if ref.valid:
            p = reference_in_base(self.center, self.pose)
            ref.pose.position.x, ref.pose.position.y, ref.pose.position.z = map(float, p)
            ref.reason = self.reference_source
        self.ref.publish(ref)
        cmd = Twist()
        if self.phase in ('entry','align','orbit','face'):
            try:
                if not ref.valid: raise ValueError('localization_or_lidar_unavailable')
                cmd.linear.x, cmd.angular.z = self.lap.step(self.orbit_center,self.pose)
                self.phase = 'complete' if self.lap.phase == 'reacquire' else self.lap.phase
            except ValueError as e:
                self.phase, self.reason = 'stopped', str(e)
        self.velocity.publish(cmd)
        self.status.publish(String(data=json.dumps(dict(stamp_ns=now, phase=self.phase, reason=self.reason,
            ready=ref.valid, progress=self.lap.progress if self.lap else 0., **self.target_status()))))

    def target_status(self):
        return {}


def main():
    rclpy.init()
    n = Course()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): n.velocity.publish(Twist())
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
