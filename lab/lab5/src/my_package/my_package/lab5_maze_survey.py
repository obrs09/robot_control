"""Survey two fixed maze tags using a calibrated camera and taped robot poses."""
import argparse
import csv
import math
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from scipy.spatial.transform import Rotation

from my_package.lab5_joint_calibration import as_pose, base_pose, collect, make_transform
from my_package.lab5_math import inverse, matrix_from_pose, world_robot_from_tag

# Suggestions in the single world frame at A: three map poses, then two checks.
PLAN = {
    1: [(0.80, -0.25, -90), (0.80, -0.60, -85), (0.80, -0.95, -95),
        (0.80, -0.45, -92), (0.80, -0.80, -88)],
    2: [(0.55, -1.80, 180), (0.20, -1.80, 175), (-0.15, -1.80, -175),
        (0.35, -1.80, -178), (0.00, -1.80, 178)],
}


def mean_transform(transforms):
    stack = np.stack(transforms)
    rotation = Rotation.from_matrix(stack[:, :3, :3]).mean().as_matrix()
    return make_transform(rotation, stack[:, :3, 3].mean(axis=0))


def survey(node, tag, vision, camera, samples, file):
    observations = []
    for index, suggested in enumerate(PLAN[tag], 1):
        role = 'fit' if index <= 3 else 'holdout'
        while True:
            entry = input(f'Tag {tag}, pose {index}/5 ({role}): {suggested} m,m,deg. '
                          'Enter = surveyed mark, or type actual x y yaw, q = stop: ').strip()
            if entry.lower() == 'q':
                raise EOFError
            try:
                pose = tuple(map(float, entry.replace(',', ' ').split())) if entry else suggested
                if len(pose) != 3 or not np.isfinite(pose).all():
                    raise ValueError
            except ValueError:
                print('Enter three finite numbers, all measured relative to A.')
                continue
            if any(np.allclose(base_pose(*pose), previous) for previous, _ in observations):
                print('Choose a distinct surveyed pose for this tag.')
                continue
            frames = collect(node, vision['camera_frame'], vision[f'tag{tag}_frame'])
            if len(frames) < 20:
                print(f'Only {len(frames)}/20 fresh frames of Tag {tag}. Check visibility and retry.')
                continue
            samples.writerows((tag, index, role, *pose, stamp, *raw) for stamp, raw in frames)
            file.flush()
            observed = mean_transform([matrix_from_pose(raw) for _, raw in frames])
            observations.append((base_pose(*pose), observed))
            print(f'Saved Tag {tag}, pose {index}, 20 frames.')
            break
    tag_pose = mean_transform([p @ camera @ d for p, d in observations[:3]])
    return tag_pose, observations


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration', required=True, type=Path, help='Part 2.1 result.yaml')
    parser.add_argument('--output', required=True, type=Path, help='new map directory')
    args = parser.parse_args()
    source = args.calibration.expanduser().resolve()
    folder = args.output.expanduser()
    config_path = Path(get_package_share_directory('my_package')) / 'config/lab5_vision.yaml'
    config = yaml.safe_load(config_path.read_text())
    vision = config['vision_pose_estimator']['ros__parameters']
    try:
        calibration = yaml.safe_load(source.read_text())
        if calibration['camera_frame'] != vision['camera_frame']:
            raise ValueError('Camera frame does not match the Part 2.1 calibration.')
        camera = matrix_from_pose(calibration['robot_camera_pose'])
        if not np.allclose(camera, calibration['R_T_C'], atol=1e-6):
            raise ValueError('Inconsistent Part 2.1 camera pose and matrix.')
        folder.mkdir(parents=True, exist_ok=False)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as err:
        parser.error(str(err))
    vision.update(robot_camera_pose=as_pose(camera), camera_extrinsic_verified=False, tag_map_verified=False)
    result = {'source_calibration': str(source), 'world_frame': vision['world_frame'],
              'camera_frame': vision['camera_frame'], 'R_T_C': camera.tolist()}
    rclpy.init()
    node = rclpy.create_node('lab5_maze_survey')
    try:
        with (folder/'samples.csv').open('x', newline='') as raw, (folder/'errors.csv').open('x', newline='') as err:
            samples, errors = csv.writer(raw), csv.writer(err)
            samples.writerow('tag pose role robot_x_m robot_y_m robot_yaw_deg tf_stamp_ns tx ty tz qx qy qz qw'.split())
            errors.writerow('tag pose role error_x_m error_y_m error_z_m planar_error_m yaw_error_deg rotation_error_deg'.split())
            for tag in PLAN:
                tag_pose, obs = survey(node, tag, vision, camera, samples, raw)
                result[f'O_T_M{tag}'] = tag_pose.tolist()
                vision[f'tag{tag}_world_pose'] = as_pose(tag_pose)
                print(f'O_T_M{tag} =\n{tag_pose}')
                for i, (known, measured) in enumerate(obs, 1):
                    estimated = world_robot_from_tag(tag_pose, measured, camera)
                    shift = estimated[:3, 3] - known[:3, 3]
                    rotation = known[:3, :3].T @ estimated[:3, :3]
                    yaw = math.degrees(math.atan2(rotation[1, 0], rotation[0, 0]))
                    angle = math.degrees(Rotation.from_matrix(rotation).magnitude())
                    planar_error = math.hypot(*shift[:2])
                    role = 'fit' if i <= 3 else 'holdout'
                    errors.writerow((tag, i, role, *shift, planar_error, yaw, angle))
                    if role == 'holdout':
                        print(f'Tag {tag} holdout {i}: xy error {100*planar_error:.2f} cm; yaw {yaw:+.2f} deg')
                err.flush()
        (folder/'matrices.yaml').write_text(yaml.safe_dump(result, sort_keys=False))
        tmp = folder/'maze_vision.yaml.tmp'
        tmp.write_text(yaml.safe_dump(config, sort_keys=False))
        tmp.replace(folder/'maze_vision.yaml')
        print('Saved maze map:', folder/'maze_vision.yaml')
    except (EOFError, KeyboardInterrupt):
        print('Stopped. Completed samples remain in', folder)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
