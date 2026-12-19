"""ROS telemetry and time-aligned independent measurements (evaluation only)."""
from collections import deque
import csv
import json
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, JointState, Image
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener, TransformException
from lighting_aim_interfaces.msg import AimStatus, MastStatus
from lighting_orbit_interfaces.msg import OrbitStatus
from lighting_tracking_interfaces.msg import TargetEstimate
from lighting_navigation_interfaces.msg import ObstacleStatus
from lighting_tag_perception.geometry import transform_matrix
from .metrics import box_gap
from .processes import atomic_json
from .resources import ResourceMonitor

TARGET = np.array([3., -1.4, 1.25])


class Recorder(Node):
    def __init__(self, out):
        super().__init__('stage6_evaluation')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.out, self.phase = out, 'startup'
        self.data, self.received, self.joints = {}, {}, {}
        self.truth = deque(maxlen=1000)
        self.samples, self.events, self.resources = [], [], []
        self.scan_count = self.image_count = 0
        self.arc_started = False
        self.obstacles = [{'x':6., 'y':0., 'sx':.1, 'sy':4.}, {'x':1., 'y':-1.4, 'sx':.3, 'sy':.3}]
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, typ, topic in [('nav', ObstacleStatus, '/navigation/status'),
            ('aim', AimStatus, '/aim/status'), ('mast', MastStatus, '/mast/status'),
            ('orbit', OrbitStatus, '/orbit/status'), ('target', TargetEstimate, '/target/status'),
            ('localized', Bool, '/tag_localization/ready'), ('emergency', Bool, '/control/emergency_stopped')]:
            self.create_subscription(typ, topic, lambda m,k=key:self.assign(k,m), retained)
        self.create_subscription(Twist, '/base_controller/cmd_vel_unstamped', lambda m:self.assign('command',m), 10)
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.image, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/sim/ground_truth', self.ground_truth, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', lambda m:self.joints.update(zip(m.name,m.position)), 10)
        self.create_subscription(Path, '/nav2_orbit/path', self.path, retained)
        self.monitor = ResourceMonitor()
        self.next_sample = self.next_resource = 0.
        self.streams = {name:(out/(name+'.csv')).open('w',newline='') for name in ('samples','resources')}
        self.writers = {}
        self.event_file = (out/'events.jsonl').open('w')
        self.path_file = (out/'plans.jsonl').open('w')

    def assign(self, key, msg):
        old = self.data.get(key)
        self.data[key], self.received[key] = msg, time.monotonic()
        if key in ('nav','orbit') and (old is None or old.state != msg.state or old.reason != msg.reason):
            self.event(key, state=msg.state, reason=msg.reason)
        if key == 'orbit' and msg.state in ('planning_arc','orbiting'):
            self.arc_started = True

    def event(self, event_type, **values):
        row = {'type':event_type, 'wall':time.monotonic(), 'sim':self.get_clock().now().nanoseconds/1e9, **values}
        self.events.append(row)
        self.event_file.write(json.dumps(row, allow_nan=False)+'\n')
        return row

    def scan(self, msg):
        self.scan_count += 1
        self.assign('scan', msg)

    def image(self, msg):
        self.image_count += 1

    def path(self, msg):
        self.event('path', points=len(msg.poses))
        self.path_file.write(json.dumps({'sim':self.get_clock().now().nanoseconds/1e9,
            'frame':msg.header.frame_id, 'xy':[[p.pose.position.x,p.pose.position.y] for p in msg.poses]})+'\n')

    def ground_truth(self, msg):
        for tf in msg.transforms:
            if tf.child_frame_id == 'lighting_robot':
                self.truth.append((Time.from_msg(tf.header.stamp).nanoseconds, transform_matrix(tf.transform)))

    def write_row(self, name, row):
        if name not in self.writers:
            self.writers[name] = csv.DictWriter(self.streams[name], fieldnames=list(row))
            self.writers[name].writeheader()
        self.writers[name].writerow(row)

    def snapshot(self):
        wall, now = time.monotonic(), self.get_clock().now().nanoseconds
        orbit, target, command = (self.data.get(k) for k in ('orbit','target','command'))
        row = {'wall':wall, 'sim':now/1e9, 'phase':self.phase, 'arc_started':self.arc_started,
               'truth_sim':None, 'x':None, 'y':None, 'radius_m':None, 'front_deg':None,
               'gap_m':None, 'beam_deg':None, 'measurement_error':'',
               'orbit_state':orbit.state if orbit else '', 'active':bool(orbit and orbit.active),
               'target_visible':bool(target and target.valid and wall-self.received['target']<.4
                   and 0 <= (now-Time.from_msg(target.header.stamp).nanoseconds)/1e9 < .4),
               'scan_count':self.scan_count, 'image_count':self.image_count,
               'linear_mps':command.linear.x if command else None,
               'angular_rps':command.angular.z if command else None,
               **{j:self.joints.get(j) for j in ('lift_joint','pan_joint','tilt_joint')}}
        # Use a slightly delayed truth pose so the joint TF at that SAME time
        # has arrived. Never silently combine different-time transforms.
        candidate = next(((stamp,pose) for stamp,pose in reversed(self.truth) if stamp <= now-80_000_000), None)
        if candidate and 0 <= now-candidate[0] < 250_000_000:
            stamp, pose = candidate
            x,y = float(pose[0,3]), float(pose[1,3])
            row.update(truth_sim=stamp/1e9, x=x, y=y,
                radius_m=math.hypot(x-3.,y+1.4), front_deg=math.degrees(math.atan2(-1.4-y,3.-x)),
                gap_m=box_gap(x,y,self.obstacles))
            try:
                light = pose @ transform_matrix(self.buffer.lookup_transform('base_link','light_frame',Time(nanoseconds=stamp)).transform)
                v = TARGET-light[:3,3]
                row['beam_deg'] = math.degrees(math.acos(float(np.clip(np.dot(v,light[:3,0])/np.linalg.norm(v),-1.,1.))))
            except TransformException as error:
                row['measurement_error'] = type(error).__name__
        else:
            row['measurement_error'] = 'missing_or_stale_truth'
        self.samples.append(row)
        self.write_row('samples',row)

    def tick_recording(self):
        now = time.monotonic()
        if now >= self.next_sample:
            self.snapshot()
            self.next_sample = now+.05
        if now >= self.next_resource:
            resource = self.monitor.sample()
            self.resources.append(resource)
            self.write_row('resources',resource)
            orbit = self.data.get('orbit')
            atomic_json(self.out/'progress.json', {'phase':self.phase,
                'orbit':orbit.state if orbit else 'starting', 'reason':orbit.reason if orbit else '',
                'sim_sec':self.get_clock().now().nanoseconds/1e9,
                'cpu_core_percent':resource['cpu_core_percent'], 'rss_mib':resource['rss_mib']})
            for file in [*self.streams.values(),self.event_file,self.path_file]: file.flush()
            self.next_resource = now+1.

    def close(self):
        for file in [*self.streams.values(),self.event_file,self.path_file]: file.close()
