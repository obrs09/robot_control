"""Joint bench calibration from independently surveyed base poses and fixed Tag 1."""
import argparse
import csv
import math
import time
from pathlib import Path

import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from my_package.lab5_math import inverse, matrix_from_pose, quaternion_from_matrix

# x forward, y left, yaw CCW about the robot centre; the last two are held out.
PLAN = [(0, 0, 0), (.18, 0, 0), (-.15, 0, 0), (.10, .12, -8),
        (.10, -.12, 8), (0, 0, 12), (0, 0, -12), (-.10, .10, 6),
        (.05, -.08, -5), (.15, .07, 5)]
UPRIGHT = matrix_from_pose([0, 0, 0, .5, -.5, -.5, .5])[:3, :3]
HEIGHT = .17 - .09


def make_transform(rotation, translation):
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = rotation, translation
    return out


def base_pose(x, y, yaw_deg):
    return make_transform(Rotation.from_euler('z', yaw_deg, degrees=True).as_matrix(), (x, y, 0))


def as_pose(t):
    return np.r_[t[:3, 3], quaternion_from_matrix(t[:3, :3])].tolist()


def fit(pairs, initial_camera):
    p, d = map(np.stack, zip(*pairs))
    initial_map = p @ initial_camera @ d
    mean_r = Rotation.from_matrix(initial_map[:, :3, :3]).mean().as_matrix() @ UPRIGHT.T
    seed = np.r_[initial_camera[:3, 3], Rotation.from_matrix(initial_camera[:3, :3]).as_rotvec(),
                 initial_map[:, :2, 3].mean(axis=0), math.atan2(mean_r[1, 0], mean_r[0, 0])]

    def unpack(v):
        camera = make_transform(Rotation.from_rotvec(v[3:6]).as_matrix(), v[:3])
        tag = make_transform(Rotation.from_euler('z', v[8]).as_matrix() @ UPRIGHT,
                             (v[6], v[7], HEIGHT))
        return camera, tag

    def residual(v):
        camera, tag = unpack(v)
        delta = inverse(tag) @ p @ camera @ d
        # Relative weighting for position vs orientation, not measured sensor noise.
        angles = Rotation.from_matrix(delta[:, :3, :3]).as_rotvec()
        return np.column_stack((delta[:, :3, 3] / .01, angles / np.deg2rad(1))).ravel()

    result = least_squares(residual, seed, loss='soft_l1', max_nfev=1000)
    singular = np.linalg.svd(result.jac, compute_uv=False)
    if not result.success or singular[-1] <= 1e-6 * singular[0]:
        raise ValueError('Fit failed or pose geometry is degenerate. Vary x, y and yaw independently.')
    return unpack(result.x)


def collect(node, camera_frame, tag_frame):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from tf2_msgs.msg import TFMessage

    frames = []
    begin = node.get_clock().now().nanoseconds
    last_stamp = begin
    def callback(msg):
        nonlocal last_stamp
        for tf in msg.transforms:
            if tf.header.frame_id != camera_frame or tf.child_frame_id != tag_frame:
                continue
            stamp = tf.header.stamp.sec * 10**9 + tf.header.stamp.nanosec
            age = (node.get_clock().now().nanoseconds - stamp) / 1e9
            if stamp <= last_stamp or not -.05 <= age <= .35:
                continue
            t, q = tf.transform.translation, tf.transform.rotation
            raw = [t.x, t.y, t.z, q.x, q.y, q.z, q.w]
            if not np.isfinite(raw).all() or t.z <= 0 or np.linalg.norm(raw[3:]) < 1e-9:
                continue
            frames.append((stamp, raw))
            last_stamp = stamp

    sub = node.create_subscription(TFMessage, '/tf', callback, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 12
        while rclpy.ok() and len(frames) < 20 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_subscription(sub)
    return frames[:20]


def main():
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='new directory for this calibration')
    args = parser.parse_args()
    folder = args.output.expanduser()
    if folder.exists():
        parser.error('Output directory already exists; choose a new run directory.')
    vision_path = Path(get_package_share_directory('my_package')) / 'config/lab5_vision.yaml'
    vision = yaml.safe_load(vision_path.read_text())['vision_pose_estimator']['ros__parameters']
    folder.mkdir(parents=True)
    rclpy.init()
    node = rclpy.create_node('lab5_joint_calibration')
    pairs = []
    try:
        with (folder/'samples.csv').open('x', newline='') as f:
            writer = csv.writer(f)
            writer.writerow('pose role robot_x_m robot_y_m robot_yaw_deg tf_stamp_ns tx ty tz qx qy qz qw'.split())
            for i, target in enumerate(PLAN, 1):
                role = 'fit' if i <= 8 else 'holdout'
                while True:
                    raw = input(f'{i}/10 {role}: place centre at {target} (m,m,deg). '
                                'Enter = exactly as marked; or type measured x y yaw; q = stop: ').strip()
                    if raw.lower() == 'q':
                        return
                    try:
                        pose = tuple(map(float, raw.replace(',', ' ').split())) if raw else target
                        if len(pose) != 3 or not np.isfinite(pose).all():
                            raise ValueError()
                    except ValueError:
                        print('Enter three finite numbers in metres, metres, degrees.')
                        continue
                    frames = collect(node, vision['camera_frame'], vision['tag1_frame'])
                    if len(frames) < 20:
                        print(f'Only {len(frames)}/20 fresh TFs; check tag visibility, frame names and clocks; retry.')
                        continue
                    observations = np.array([v for _, v in frames])
                    mean = make_transform(Rotation.from_quat(observations[:, 3:]).mean().as_matrix(),
                                          observations[:, :3].mean(axis=0))
                    pairs.append((base_pose(*pose), mean))
                    writer.writerows((i, role, *pose, stamp, *v) for stamp, v in frames)
                    f.flush()
                    print(f'Saved pose {i}: 20 frames.')
                    break
        camera, tag = fit(pairs[:8], matrix_from_pose(vision['robot_camera_pose']))
        with (folder/'errors.csv').open('x', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['pose','role','error_x_m','error_y_m','error_z_m','planar_error_m','yaw_error_deg'])
            for i, (base, observed) in enumerate(pairs, 1):
                estimated = tag @ inverse(observed) @ inverse(camera)
                shift = estimated[:3, 3] - base[:3, 3]
                relative = base[:3, :3].T @ estimated[:3, :3]
                yaw = math.degrees(math.atan2(relative[1, 0], relative[0, 0]))
                role = 'fit' if i <= 8 else 'holdout'
                error = float(np.linalg.norm(shift[:2]))
                wr.writerow((i, role, *shift, error, yaw))
                if role == 'holdout':
                    print(f'Holdout {i}: position error {error*100:.2f} cm, yaw error {yaw:+.2f} deg')
        result = dict(camera_frame=vision['camera_frame'], tag_frame=vision['tag1_frame'],
                      robot_camera_pose=as_pose(camera), tag1_world_pose=as_pose(tag),
                      R_T_C=camera.tolist(), O_T_M=tag.tolist(),
                      tag_height_m=.17, robot_reference_height_m=.09)
        tmp = folder/'result.yaml.tmp'
        tmp.write_text(yaml.safe_dump(result, sort_keys=False))
        tmp.replace(folder/'result.yaml')
        print('R_T_C =\n', camera, '\nO_T_M =\n', tag, '\nSaved:', folder/'result.yaml')
    except (KeyboardInterrupt, EOFError):
        print('Collection stopped. Completed poses remain in samples.csv.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
