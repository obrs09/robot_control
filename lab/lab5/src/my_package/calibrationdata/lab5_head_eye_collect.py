#!/usr/bin/env python3
"""Lab 5, Part 1: estimate robot_T_camera from an upright wall-mounted AprilTag.

Assumptions (IMPORTANT):
  * Robot uses ROS convention: x forward, y left, z up.
  * The tag is UPRIGHT, right-side up, and faces the robot, with no tilt.
  * World (O) origin is on the FLOOR below the tag center.
  * World +x points TOWARD the tag/wall, +y points left when facing it,
    and +z points upward.
  * The robot reference point is at the center of base_link, at height
    --robot-z above the floor (usually 0.0).
  * Measured (robot_x, robot_y, robot_yaw_deg) are in this O frame.
  * The TF is camera optical -> tag, with z from the camera into the scene.

Never interpret an O-frame measurement as an R-frame measurement. The robot
heading is explicitly accounted for in each trial.

Usage:
  python3 lab5_head_eye_collect.py --tag-height 0.28 --poses 8 \
      --camera-frame camera --tag-frame tag_1

Keep the camera, rectifier, and apriltag_ros running during collection.
Requires ROS 2 (rclpy, tf2_ros) and python3-numpy.
"""

import argparse
import csv
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException


def rot_z(degrees):
    a = math.radians(degrees)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def rot_from_xyzw(x, y, z, w):
    q = np.array([x, y, z, w], dtype=float)
    n = np.linalg.norm(q)
    if n < 1e-12:
        raise ValueError("Invalid zero-length orientation quaternion")
    x, y, z, w = q / n
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
    ])


def average_rotation(rotations):
    """Nearest proper rotation to the arithmetic rotation-matrix mean."""
    m = np.mean(np.stack(rotations), axis=0)
    u, _, vt = np.linalg.svd(m)
    d = np.diag([1.0, 1.0, np.linalg.det(u @ vt)])
    return u @ d @ vt


def quat_xyzw_from_rot(r):
    """Rotation matrix -> quaternion in ROS x,y,z,w ordering."""
    tr = float(np.trace(r))
    if tr > 0:
        s = math.sqrt(tr+1.0)*2
        w, x, y, z = .25*s, (r[2,1]-r[1,2])/s, (r[0,2]-r[2,0])/s, (r[1,0]-r[0,1])/s
    elif r[0,0] > r[1,1] and r[0,0] > r[2,2]:
        s = math.sqrt(max(0.0, 1+r[0,0]-r[1,1]-r[2,2]))*2
        w, x, y, z = (r[2,1]-r[1,2])/s, .25*s, (r[0,1]+r[1,0])/s, (r[0,2]+r[2,0])/s
    elif r[1,1] > r[2,2]:
        s = math.sqrt(max(0.0, 1+r[1,1]-r[0,0]-r[2,2]))*2
        w, x, y, z = (r[0,2]-r[2,0])/s, (r[0,1]+r[1,0])/s, .25*s, (r[1,2]+r[2,1])/s
    else:
        s = math.sqrt(max(0.0, 1+r[2,2]-r[0,0]-r[1,1]))*2
        w, x, y, z = (r[1,0]-r[0,1])/s, (r[0,2]+r[2,0])/s, (r[1,2]+r[2,1])/s, .25*s
    q = np.array([x,y,z,w], dtype=float)
    q /= np.linalg.norm(q)
    if q[3] < 0:
        q *= -1
    return q


def angular_difference_deg(a, b):
    r = a.T @ b
    return math.degrees(math.acos(float(np.clip((np.trace(r)-1)/2, -1, 1))))


def get_samples(node, buffer, args):
    measurements = []
    previous_stamp = None
    deadline = time.monotonic() + args.capture_timeout
    while len(measurements) < args.frames_per_pose and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.075)
        try:
            tf = buffer.lookup_transform(args.camera_frame, args.tag_frame, Time())
        except TransformException:
            continue
        stamp = (tf.header.stamp.sec, tf.header.stamp.nanosec)
        if stamp == previous_stamp:
            continue
        previous_stamp = stamp
        stamp_ns = stamp[0]*1_000_000_000 + stamp[1]
        age = (node.get_clock().now().nanoseconds - stamp_ns)/1e9
        if age < -0.5 or age > args.max_tf_age:
            continue
        t = tf.transform.translation
        q = tf.transform.rotation
        pos = np.array([t.x, t.y, t.z], dtype=float)
        if not np.isfinite(pos).all() or pos[2] <= 0:
            continue
        r = rot_from_xyzw(q.x, q.y, q.z, q.w)
        measurements.append((pos, r, stamp))
    return measurements


def read_pose(i):
    while True:
        raw = input(f"Pose {i}: measured ROBOT x[m] y[m] heading[deg] in O frame (or q): ").strip()
        if raw.lower() in {'q', 'quit', 'exit'}:
            return None
        try:
            tokens = raw.replace(',', ' ').split()
            if len(tokens) != 3:
                raise ValueError("expected exactly three numbers")
            x, y, yaw = map(float, tokens)
            if not np.isfinite([x,y,yaw]).all():
                raise ValueError("nonfinite values")
            return x, y, yaw
        except ValueError as err:
            print(f"  Invalid entry ({err}). Example: -1.20 0.10 5")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--tag-height', type=float, required=True, help='measured tag CENTER height above floor (m)')
    p.add_argument('--tag-x', type=float, default=0.0, help='tag center world x in m (default 0)')
    p.add_argument('--tag-y', type=float, default=0.0, help='tag center world y in m (default 0)')
    p.add_argument('--robot-z', type=float, default=0.0, help='robot frame origin height above floor (m)')
    p.add_argument('--poses', type=int, default=8, help='number of different robot poses')
    p.add_argument('--frames-per-pose', type=int, default=20)
    p.add_argument('--capture-timeout', type=float, default=12.0)
    p.add_argument('--max-tf-age', type=float, default=1.0)
    p.add_argument('--camera-frame', default='camera')
    p.add_argument('--tag-frame', default='tag_1')
    p.add_argument('--output-prefix', default='lab5_head_eye')
    args = p.parse_args()
    if args.tag_height <= 0 or args.poses < 2 or args.frames_per_pose < 1:
        p.error('tag-height must be >0, poses >=2, frames-per-pose >=1')

    # Columns = unit axes of the PnP tag frame expressed in world frame:
    # tag +x points to viewer's right = world -y;
    # tag +y points up = world +z;
    # tag +z points outward toward robot = world -x.
    R_OM = np.array([[0.,0.,-1.], [-1.,0.,0.], [0.,1.,0.]])
    t_OM = np.array([args.tag_x, args.tag_y, args.tag_height])

    rclpy.init()
    node = Node('lab5_head_eye_calibrator')
    tf_buffer = Buffer()
    listener = TransformListener(tf_buffer, node)  # keep a live reference
    trial_rows = []
    raw_rows = []
    print('\nWORLD SETUP: O at floor below tag; +X toward wall; +Y left; +Z up.')
    print('The marker MUST be upright, level, facing the robot, and fixed in place.')
    print(f'Listening to TF: {args.camera_frame} -> {args.tag_frame}')
    print('For each pose: stop the robot, measure robot base reference x/y/yaw, then press Enter.\n')
    try:
        for i in range(1, args.poses+1):
            inp = read_pose(i)
            if inp is None:
                break
            x, y, yaw = inp
            input('  Robot stopped and tag visible? Press Enter to acquire TF samples...')
            samples = get_samples(node, tf_buffer, args)
            if len(samples) < args.frames_per_pose:
                print(f'  WARNING: only {len(samples)} valid NEW TF frames were collected; need {args.frames_per_pose}.')
                print('  Check camera/tag frames, visibility, camera clock, and image_rect output. Repeating pose.')
                continue

            R_OR = rot_z(yaw)
            t_OR = np.array([x,y,args.robot_z])
            R_RM = R_OR.T @ R_OM
            t_RM = R_OR.T @ (t_OM - t_OR)
            tf_rotations, tf_translations = [], []
            for t_CM, R_CM, stamp in samples:
                R_RC = R_RM @ R_CM.T
                t_RC = t_RM - R_RC @ t_CM
                tf_rotations.append(R_RC)
                tf_translations.append(t_RC)
                raw_rows.append([i,x,y,yaw,stamp[0],stamp[1],*t_CM.tolist(),*t_RC.tolist()])
            t_avg = np.mean(tf_translations,axis=0)
            R_avg = average_rotation(tf_rotations)
            trial_rows.append((i,x,y,yaw,t_avg,R_avg,np.std(tf_translations,axis=0)))
            print(f'  Pose {i}: camera in robot = {np.round(t_avg,4)} m; '
                  f'within-pose xyz std = {np.round(np.std(tf_translations,axis=0),4)} m')

        if len(trial_rows) < 2:
            print('At least 2 valid robot poses needed; 5–10 are required by Lab 5.')
            return
        results_t = np.stack([r[4] for r in trial_rows])
        results_R = [r[5] for r in trial_rows]
        t_final = np.mean(results_t,axis=0)
        R_final = average_rotation(results_R)
        q_final = quat_xyzw_from_rot(R_final)
        T_final = np.eye(4)
        T_final[:3,:3] = R_final
        T_final[:3,3] = t_final
        pos_residuals = results_t - t_final
        angle_residuals = [angular_difference_deg(R_final,r) for r in results_R]
        std_t = np.std(results_t, axis=0, ddof=1)
        print('\n========== FINAL  ^R T_C (robot_T_camera) ==========')
        for row in T_final:
            print('  '+' '.join(f'{v:+.6f}' for v in row))
        print(f'Camera translation [x,y,z] m: {t_final.round(6).tolist()}')
        print(f'Camera quaternion [x,y,z,w]: {q_final.round(7).tolist()}')
        print(f'Between-pose translation std [x,y,z] m: {std_t.round(5).tolist()}')
        print(f'Between-pose angle residuals [deg]: {np.round(angle_residuals,3).tolist()}')
        print(f'Number of valid robot poses: {len(trial_rows)}')
        print('===================================================\n')

        prefix = Path(args.output_prefix).expanduser()
        prefix.parent.mkdir(parents=True,exist_ok=True)
        with open(str(prefix)+'_samples.csv','w',newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['pose','robot_O_x','robot_O_y','robot_O_yaw_deg','tf_sec','tf_nanosec',
                         'tag_C_x','tag_C_y','tag_C_z','camera_R_x','camera_R_y','camera_R_z'])
            wr.writerows(raw_rows)
        with open(str(prefix)+'_poses.csv','w',newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['pose','robot_O_x','robot_O_y','robot_O_yaw_deg',
                         'camera_R_x','camera_R_y','camera_R_z',
                         'within_pose_std_x','within_pose_std_y','within_pose_std_z',
                         'angular_deviation_from_final_deg'])
            for r,angle in zip(trial_rows,angle_residuals):
                wr.writerow([r[0],r[1],r[2],r[3],*r[4],*r[6],angle])
        # This file is a convenient record; Part 2 must declare matching parameter names.
        with open(str(prefix)+'_results.yaml','w') as f:
            f.write('head_eye_calibration:\n  ros__parameters:\n')
            f.write('    robot_frame: "base_link"\n')
            f.write(f'    camera_frame: "{args.camera_frame}"\n')
            f.write(f'    tag_frame: "{args.tag_frame}"\n')
            f.write('    translation_xyz: ['+', '.join(f'{v:.8f}' for v in t_final)+']\n')
            f.write('    rotation_xyzw: ['+', '.join(f'{v:.9f}' for v in q_final)+']\n')
            f.write('    rotation_matrix_row_major: ['+', '.join(f'{v:.8f}' for v in R_final.flatten())+']\n')
        print(f'Files: {prefix}_samples.csv, {prefix}_poses.csv, {prefix}_results.yaml')
        print('Note: errors reflect repeatability, not independent ground-truth accuracy.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
