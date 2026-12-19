"""Read-only Lab 5 trial recorder. Distances in metres, yaw angles in degrees."""
import csv
import json
import math
import time
from datetime import datetime, timezone
from functools import partial
from pathlib import Path
from tempfile import mkdtemp

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Int32, String
from tf2_msgs.msg import TFMessage

from my_package.lab5_math import matrix_from_pose, world_robot_from_tag, yaw_from_quaternion


POSE = ('x', 'y', 'z', 'yaw_deg')
RAW = ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')
SPEED = ('v_m_s', 'w_rad_s')
COMMANDS = {'cmd': '/cmd_vel', 'avoid': '/obstacle_avoidance/cmd_vel',
            'vision_cmd': '/vision_feedback/cmd_vel', 'odom_cmd': '/feedback/cmd_vel'}
SIGNALS = {'source': (String, '/lab5/pose_source'), 'state': (String, '/lab5/route_state'),
           'expected_tag': (Int32, '/lab5/expected_tag_id'), 'route_active': (Bool, '/lab5/route_active')}
COLUMNS = {'raw1': RAW, 'raw2': RAW, 'tag1': POSE, 'tag2': POSE, 'control': POSE,
           'goal': POSE, 'odom': POSE, **{name: SPEED for name in COMMANDS}}


def planar_error(pose, goal):
    angle = (goal[3] - pose[3] + 180.0) % 360.0 - 180.0
    return math.hypot(goal[0] - pose[0], goal[1] - pose[1]), angle


def stamp_ns(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def pose_values(pose):
    t, q = pose.position, pose.orientation
    yaw = yaw_from_quaternion((q.x, q.y, q.z, q.w))
    return t.x, t.y, t.z, math.degrees(yaw)


class TrialRecorder(Node):
    def __init__(self):
        super().__init__('lab5_recorder')
        def param(name, default):
            return self.declare_parameter(name, default).value

        self.mode = param('experiment', 'maze')
        if self.mode not in ('part21', 'part22', 'maze'):
            raise ValueError('experiment must be part21, part22 or maze')
        self.test = self.mode != 'maze'
        self.auto_goal = param('auto_goal', False) and self.mode == 'part22'
        self.test_pose_pub = None
        if self.auto_goal:
            self.test_pose_pub = self.create_publisher(PoseStamped, '/lab5/part22/pose', 10)
            self.create_subscription(String, '/lab5/part22/state', partial(self.on_signal, 'state'), 10)
        root = Path(param('output_dir', '~/lab5_runs')).expanduser()
        label = param('trial_label', '')
        self.reference = (param('target_x', 0.20 if self.mode == 'part22' else 0.0),
                          param('target_y', 0.0), 0.0, param('target_yaw_deg', 0.0))
        config = Path(get_package_share_directory('my_package')) / 'config/lab5_vision.yaml'
        maze_config = param('maze_vision_config', str(config))
        if self.mode == 'maze':
            config = Path(maze_config).expanduser()
        with config.open() as f:
            vision = yaml.safe_load(f)['vision_pose_estimator']['ros__parameters']
        self.camera_frame = vision['camera_frame']
        self.world_frame = vision['world_frame']
        self.tag_ids = {vision['tag1_frame']: 1, vision['tag2_frame']: 2}
        self.max_age = float(vision['max_tag_age_s'])
        camera_pose = vision['robot_camera_pose']
        # Assumed lab bench map: tag faces the start, +X forward, +Y left.
        bench = param('test_tag_pose', [1.0, 0.0, 0.08, 0.5, -0.5, -0.5, 0.5])
        calibration = param('test_calibration', '')
        if calibration:
            if not self.test:
                raise ValueError('A test-area calibration cannot be used as a maze map')
            with Path(calibration).expanduser().open() as f:
                calibrated = yaml.safe_load(f)
            if (calibrated['camera_frame'], calibrated['tag_frame']) != (self.camera_frame, vision['tag1_frame']):
                raise ValueError('Calibration frame names differ from the active camera/Tag 1 frames')
            camera_pose = calibrated['robot_camera_pose']
            bench = calibrated['tag1_world_pose']
        self.robot_camera = matrix_from_pose(camera_pose)
        self.test_tag = matrix_from_pose(bench)
        self.cache = {}
        self.start = time.monotonic()
        self.last_sample = self.start
        self.was_missing = False
        self.missing_s = 0.0
        self.count = self.observed = 0
        self.sum_sq = self.sum_angle_sq = 0.0
        self.error_count = 0
        self.last_row = {}
        self.first_pose = None
        self.closed = False
        root.mkdir(parents=True, exist_ok=True)
        utc = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        self.folder = Path(mkdtemp(prefix=f'{utc}_{self.mode}_', dir=root))
        metadata = {'experiment': self.mode, 'trial_label': label, 'auto_goal': self.auto_goal, 'start_utc': utc,
                    'test_calibration': calibration, 'effective_robot_camera_pose': camera_pose,
                    'vision_config_path': str(config), 'vision_config': vision, 'test_tag1_world_pose': bench if self.test else None,
                    'reference_x_y_yaw_deg': [self.reference[i] for i in (0, 1, 3)] if self.test else None,
                    'pose_frame': 'test_start' if self.test else self.world_frame,
                    'vision_basis': ('joint bench calibration' if calibration else 'provisional test geometry')
                                    if self.test else 'live vision estimator',
                    'sample_hz': 10}
        (self.folder / 'run.json').write_text(json.dumps(metadata, indent=2), encoding='utf-8')
        fields = ['elapsed_s', 'ros_time_ns', *SIGNALS, 'vision_tag', 'vision_status',
                  'vision_position_error_m', 'vision_heading_error_deg',
                  'control_position_error_m', 'control_heading_error_deg','odom_frame']
        for key, names in COLUMNS.items():
            fields += [key + '_stamp_ns', *(key + '_' + n for n in names)]
        self.file = (self.folder / 'samples.csv').open('x', newline='', encoding='utf-8')
        self.writer = csv.DictWriter(self.file, fieldnames=fields)
        self.writer.writeheader()
        self.file.flush()

        self.create_subscription(TFMessage, '/tf', self.on_tf, qos_profile_sensor_data)
        if not self.test:
            for key, topic in [('tag1', '/vision/tag1/pose'), ('tag2', '/vision/tag2/pose'),
                               ('control', '/lab5/current_pose'), ('goal', '/lab5/goal_pose')]:
                self.create_subscription(PoseStamped, topic, partial(self.on_pose, key), qos_profile_sensor_data)
            for key, (msg_type, topic) in SIGNALS.items():
                self.create_subscription(msg_type, topic, partial(self.on_signal, key), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        for key, topic in COMMANDS.items():
            if self.auto_goal and key == 'vision_cmd':
                topic = '/lab5/part22/cmd_vel'
            self.create_subscription(Twist, topic, partial(self.on_cmd, key), qos_profile_sensor_data)
        self.timer = self.create_timer(0.1, self.sample)
        self.get_logger().info(f'Recording {self.mode} to {self.folder}')

    def remember(self, key, stamp, values):
        if stamp > 0 and (key not in self.cache or stamp >= self.cache[key][0]):
            self.cache[key] = (stamp, values)

    def on_tf(self, msg):
        for tf in msg.transforms:
            tag = self.tag_ids.get(tf.child_frame_id)
            if not tag or tf.header.frame_id != self.camera_frame:
                continue
            t, q = tf.transform.translation, tf.transform.rotation
            raw = (t.x, t.y, t.z, q.x, q.y, q.z, q.w)
            stamp = stamp_ns(tf.header)
            self.remember(f'raw{tag}', stamp, raw)
            if self.test and tag == 1:
                try:
                    T = world_robot_from_tag(self.test_tag, matrix_from_pose(raw), self.robot_camera)
                except ValueError:
                    continue
                yaw = math.degrees(math.atan2(T[1, 0], T[0, 0]))
                self.remember('tag1', stamp, (*T[:3, 3], yaw))
                if self.test_pose_pub is not None:
                    pose = PoseStamped()
                    pose.header.stamp = tf.header.stamp
                    pose.header.frame_id = 'test_start'
                    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, T[:3, 3])
                    pose.pose.orientation.z = math.sin(math.radians(yaw) / 2)
                    pose.pose.orientation.w = math.cos(math.radians(yaw) / 2)
                    self.test_pose_pub.publish(pose)

    def on_pose(self, key, msg):
        if msg.header.frame_id == self.world_frame:
            self.remember(key, stamp_ns(msg.header), pose_values(msg.pose))

    def on_odom(self, msg):
        stamp = stamp_ns(msg.header)
        self.remember('odom', stamp, pose_values(msg.pose.pose))
        self.remember('odom_frame', stamp, msg.header.frame_id)

    def on_cmd(self, key, msg):
        self.remember(key, self.get_clock().now().nanoseconds, (msg.linear.x, msg.angular.z))

    def on_signal(self, key, msg):
        self.remember(key, self.get_clock().now().nanoseconds, msg.data)

    def sample(self):
        if self.closed:
            return
        now = time.monotonic()
        ns = self.get_clock().now().nanoseconds
        values = {}
        row = {'elapsed_s': round(now - self.start, 4), 'ros_time_ns': ns}
        for key, (stamp, value) in self.cache.items():
            limit = self.max_age if key.startswith(('raw', 'tag')) else 0.5
            if not -0.1 <= (ns - stamp) / 1e9 <= limit:
                continue
            values[key] = value
            if key in COLUMNS:
                row[key + '_stamp_ns'] = stamp
                row.update(zip([key + '_' + n for n in COLUMNS[key]], value))
            else:
                row[key] = value
        tag = 1 if self.test else values.get('expected_tag')
        goal = self.reference if self.test else values.get('goal')
        if self.test:
            row.update(zip(['goal_' + n for n in POSE], goal))
        vision = values.get(f'tag{tag}')
        if tag in (1, 2):
            row['vision_tag'] = tag
            row['vision_status'] = 'fresh' if vision is not None else 'missing'
        else:
            row['vision_status'] = 'not_requested' if tag == -1 else 'unknown_leg'
        if vision is not None:
            self.observed += 1
            if self.first_pose is None:
                self.first_pose = vision
            if goal is not None:
                pos, angle = planar_error(vision, goal)
                row['vision_position_error_m'], row['vision_heading_error_deg'] = pos, angle
                self.sum_sq += pos**2
                self.sum_angle_sq += angle**2
                self.error_count += 1
        if self.auto_goal:
            tracking = row.get('state') in ('DRIVE', 'TURN', 'SETTLE', 'COMPLETE')
            row['source'] = 'VISION' if tracking and vision is not None else 'STOP'
            if row['source'] == 'VISION':
                values['control'] = vision
                row['control_stamp_ns'] = row['tag1_stamp_ns']
                row.update(zip(['control_' + n for n in POSE], vision))
        if 'control' in values and goal is not None:
            pos, angle = planar_error(values['control'], goal)
            row['control_position_error_m'], row['control_heading_error_deg'] = pos, angle
        if self.was_missing:
            self.missing_s += now - self.last_sample
        self.was_missing = row['vision_status'] == 'missing'
        self.last_sample = now
        self.last_row = row
        self.count += 1
        self.writer.writerow(row)
        self.file.flush()
        if self.auto_goal and row.get('state') in ('COMPLETE', 'TIMEOUT'):
            reason = 'goal_reached' if row['state'] == 'COMPLETE' else 'goal_timeout'
            self.finish(reason)
            self.get_logger().info(f'{reason}: saved {self.folder}')
        elif self.mode == 'maze' and str(row.get('state', '')).startswith('COMPLETE'):
            self.finish('maze_complete')

    def finish(self, reason):
        if self.closed:
            return
        self.closed = True
        self.file.close()
        summary = {'experiment': self.mode, 'end_reason': reason, 'samples': self.count,
                   'fresh_vision_samples': self.observed, 'missing_vision_s': round(self.missing_s, 4),
                   'duration_s': self.last_row.get('elapsed_s', 0),
                   'vision_position_rms_to_goal_m': math.sqrt(self.sum_sq/self.error_count) if self.error_count else '',
                   'vision_heading_rms_to_goal_deg': math.sqrt(self.sum_angle_sq/self.error_count) if self.error_count else ''}
        for i, name in enumerate(POSE):
            summary['first_vision_' + name] = self.first_pose[i] if self.first_pose is not None else ''
        for key in ('vision_status', 'source', 'state', 'vision_position_error_m', 'vision_heading_error_deg',
                    'control_position_error_m', 'control_heading_error_deg'):
            summary['final_' + key] = self.last_row.get(key, '')
        for group in ('tag1', 'tag2', 'control', 'goal'):
            for name in POSE:
                summary['final_' + group + '_' + name] = self.last_row.get(group + '_' + name, '')
        for name in ('measured_x_m', 'measured_y_m', 'measured_yaw_deg'):
            summary[name] = ''
        with (self.folder / 'trials.csv').open('x', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=summary)
            writer.writeheader()
            writer.writerow(summary)


def main(args=None):
    rclpy.init(args=args)
    node = TrialRecorder()
    try:
        while rclpy.ok() and not (node.auto_goal and node.closed):
            rclpy.spin_once(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.finish('recording_stopped')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
