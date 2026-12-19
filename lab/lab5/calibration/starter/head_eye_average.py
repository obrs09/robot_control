#!/usr/bin/env python3
"""Lab 5 Part 1: calibrate robot-to-camera rigid transform from matched poses.

Each CSV row contains a known world->robot pose and a measured camera->tag
pose for a stationary AprilTag. The fixed world->tag pose must be measured
independently in the SAME world frame as the robot poses.

Convention: A_T_B transforms coordinates expressed in B into A.
For each sample: R_T_C = inverse(O_T_R) @ O_T_M @ inverse(C_T_M).

Requires numpy, scipy. Quaternion field order: (x, y, z, w).
"""

import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


FIELDS = (
    'sample',
    'or_x', 'or_y', 'or_z', 'or_qx', 'or_qy', 'or_qz', 'or_qw',
    'cm_x', 'cm_y', 'cm_z', 'cm_qx', 'cm_qy', 'cm_qz', 'cm_qw',
)


def pose_to_matrix(pose):
    """Pose [x,y,z,qx,qy,qz,qw] -> 4x4 homogeneous transform."""
    p = np.asarray(pose, dtype=float)
    if p.shape != (7,) or not np.all(np.isfinite(p)):
        raise ValueError('A pose must have 7 finite values: x y z qx qy qz qw')
    q = p[3:]
    if np.linalg.norm(q) < 1e-8:
        raise ValueError('Quaternion has zero length')
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(q / np.linalg.norm(q)).as_matrix()
    T[:3, 3] = p[:3]
    return T


def read_samples(path):
    with path.open(newline='', encoding='utf-8') as f:
        reader = csv.DictReader(f)
        missing = set(FIELDS) - set(reader.fieldnames or [])
        if missing:
            raise ValueError(f'Missing CSV columns: {sorted(missing)}')
        rows = []
        for line_num, row in enumerate(reader, start=2):
            if not row['sample'] or row['sample'].startswith('#'):
                continue
            try:
                or_pose = [float(row[k]) for k in FIELDS[1:8]]
                cm_pose = [float(row[k]) for k in FIELDS[8:15]]
            except (ValueError, TypeError) as exc:
                raise ValueError(f'Invalid pose on CSV line {line_num}: {exc}') from exc
            rows.append((row['sample'], pose_to_matrix(or_pose), pose_to_matrix(cm_pose)))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--csv', type=Path, required=True, help='CSV of matched robot and camera/tag poses')
    parser.add_argument('--marker-pose', type=float, nargs=7, metavar=('X','Y','Z','QX','QY','QZ','QW'), required=True,
                        help='Independently measured fixed O_T_M pose (meters and quaternion x y z w)')
    args = parser.parse_args()
    T_OM = pose_to_matrix(args.marker_pose)
    samples = read_samples(args.csv)
    if not samples:
        parser.error('The CSV has no samples; fill in measured poses first.')
    if len(samples) < 5 or len(samples) > 10:
        print(f'NOTE: Lab 5 specifies 5-10 poses; received {len(samples)} samples.')

    candidate_Ts = []
    for name, T_OR, T_CM in samples:
        T_RC = np.linalg.inv(T_OR) @ T_OM @ np.linalg.inv(T_CM)
        candidate_Ts.append(T_RC)
        print(f'{name}: camera position in robot frame (m) = {np.array2string(T_RC[:3,3], precision=5)}')

    translations = np.array([T[:3, 3] for T in candidate_Ts])
    rots = Rotation.from_matrix(np.array([T[:3, :3] for T in candidate_Ts]))
    mean_t = np.mean(translations, axis=0)
    mean_rot = rots.mean()  # valid average on SO(3); do not average Euler angles
    mean_q = mean_rot.as_quat()   # qx, qy, qz, qw
    if mean_q[3] < 0:
        mean_q *= -1

    T_average = np.eye(4)
    T_average[:3, :3] = mean_rot.as_matrix()
    T_average[:3, 3] = mean_t

    translation_errors = np.linalg.norm(translations - mean_t, axis=1)
    rotation_errors_deg = np.degrees((mean_rot.inv() * rots).magnitude())
    print('\n=== Estimated robot -> camera extrinsic (R_T_C) ===')
    for row in T_average:
        print(' '.join(f'{v: .7f}' for v in row))
    print('\nTranslation xyz (meters):', *[f'{v:.6f}' for v in mean_t])
    print('Quaternion xyzw:', *[f'{v:.7f}' for v in mean_q])
    print(f'Translation residual RMS: {np.sqrt(np.mean(translation_errors**2)):.6f} m')
    print(f'Rotation residual RMS: {np.sqrt(np.mean(rotation_errors_deg**2)):.4f} degrees')
    if len(samples) > 1:
        print('Translation std per axis (m):', *[f'{v:.6f}' for v in np.std(translations, axis=0, ddof=1)])
    print('\nFor RViz/TF, after checking the camera frame ID, publish as:')
    print('ros2 run tf2_ros static_transform_publisher '
          f'--x {mean_t[0]:.6f} --y {mean_t[1]:.6f} --z {mean_t[2]:.6f} '
          f'--qx {mean_q[0]:.7f} --qy {mean_q[1]:.7f} '
          f'--qz {mean_q[2]:.7f} --qw {mean_q[3]:.7f} '
          '--frame-id base_link --child-frame-id camera')
    print('Replace "camera" with the actual frame_id of your camera if different.')


if __name__ == '__main__':
    main()
