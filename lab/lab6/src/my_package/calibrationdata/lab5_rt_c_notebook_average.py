#!/usr/bin/env python3
"""Lab 5 AprilTag 1 -- reproduce and average the user's notebook-style matrices.

Only the requested calculation is performed:

    T = homogeneous_matrix(tf_translation, tf_quaternion_xyzw)
    R_T_C = R_T_M @ T

Use: python3 lab5_rt_c_notebook_average.py
     python3 lab5_rt_c_notebook_average.py --input my_real_trials.csv

The bundled CSV contains NINE SIMULATED rows and ONE user-supplied reading.
It is for code testing, not a measured 10-trial calibration.

Coordinate convention used to construct R_T_M is the user's earlier notebook:
  Tag is a horizontal distance 'distance_m' ahead of the robot when yaw=0.
  Robot center is 0.09 m high; tag center 0.17 m high (delta=0.08 m).
  R_T_M rotation at yaw=0 is [[0,0,-1],[-1,0,0],[0,1,0]].
  Nonzero yaw is applied by Rz(-yaw_deg) to rotation and displacement.

Important interpretation: if T is taken directly from `tf2_echo camera 1`,
ROS defines it as ^C T_M, so R_T_M @ T is NOT the standard ^R T_C.
This script intentionally reproduces your chosen notebook multiplication and
labels output accordingly. It does not validate a Part 2 navigation transform.
"""

import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent
EXAMPLE_CSV = ROOT / "lab5_apriltag1_demo_10_trials.csv"
ROBOT_CENTER_HEIGHT_M = 0.09
TAG_CENTER_HEIGHT_M = 0.17
HEIGHT_DIFFERENCE_M = TAG_CENTER_HEIGHT_M - ROBOT_CENTER_HEIGHT_M

# Exactly the rotation specified in the earlier notebook's R_T_M.
R0 = np.array([
    [0.0, 0.0, -1.0],
    [-1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
])
FIELDS = (
    "trial", "source", "distance_m", "yaw_deg",
    "tx", "ty", "tz", "qx", "qy", "qz", "qw"
)


def as_homogeneous(rot, translation):
    matrix = np.eye(4, dtype=float)
    matrix[:3, :3] = rot
    matrix[:3, 3] = translation
    return matrix


def make_R_T_M(distance_m, yaw_deg):
    """Notebook R_T_M extended to a measured relative robot yaw."""
    if distance_m <= 0:
        raise ValueError("Robot-to-tag distance must be positive")
    yaw_rotation = Rotation.from_euler("z", -yaw_deg, degrees=True).as_matrix()
    tag_position_robot = yaw_rotation @ np.array([
        distance_m, 0.0, HEIGHT_DIFFERENCE_M
    ])
    return as_homogeneous(yaw_rotation @ R0, tag_position_robot)


def make_T_from_tf(row):
    translation = np.array([float(row[k]) for k in ("tx", "ty", "tz")])
    quaternion = np.array([float(row[k]) for k in ("qx", "qy", "qz", "qw")])
    if not np.isfinite(np.r_[translation, quaternion]).all():
        raise ValueError(f"Trial {row['trial']}: non-finite TF values")
    if np.linalg.norm(quaternion) < 1e-10:
        raise ValueError(f"Trial {row['trial']}: zero quaternion")
    return as_homogeneous(Rotation.from_quat(quaternion).as_matrix(), translation)


def load_csv(path):
    with Path(path).open(newline="", encoding="utf-8-sig") as file:
        reader = csv.DictReader(file)
        missing = set(FIELDS) - set(reader.fieldnames or [])
        if missing:
            raise ValueError(f"Missing CSV columns: {', '.join(sorted(missing))}")
        rows = list(reader)
    if not rows:
        raise ValueError("The input CSV has no trials")
    for row in rows:
        source = row["source"].strip().upper()
        if source not in ("MEASURED", "SIMULATED"):
            raise ValueError(f"Trial {row['trial']}: source must be MEASURED or SIMULATED")
    return rows


def average_matrices(matrices):
    """Average xyz; average orientation on SO(3), not element-by-element."""
    stacked = np.stack(matrices, axis=0)
    mean_t = stacked[:, :3, 3].mean(axis=0)
    mean_rotation = Rotation.from_matrix(stacked[:, :3, :3]).mean()
    mean = as_homogeneous(mean_rotation.as_matrix(), mean_t)
    pos_rmse = float(np.sqrt(np.mean(np.sum((stacked[:, :3, 3] - mean_t)**2, axis=1))))
    angular_difference = mean_rotation.inv() * Rotation.from_matrix(stacked[:, :3, :3])
    ang_rmse_deg = float(np.sqrt(np.mean(np.rad2deg(angular_difference.magnitude())**2)))
    return mean, pos_rmse, ang_rmse_deg


def save_outputs(out_dir, prefix, rows, matrices, average, pos_rmse, angle_rmse):
    out_dir.mkdir(parents=True, exist_ok=True)
    np.savetxt(out_dir / f"{prefix}_R_T_C_average.txt", average, fmt="%.9f")
    np.save(out_dir / f"{prefix}_R_T_C_average.npy", average)

    quaternion = Rotation.from_matrix(average[:3, :3]).as_quat()
    source_counts = {s: sum(r["source"].strip().upper() == s for r in rows)
                     for s in ("MEASURED", "SIMULATED")}
    heading = ("SIMULATED EXAMPLE — NOT MEASURED CALIBRATION"
               if source_counts["SIMULATED"] else "USER-ENTERED MEASUREMENTS — VERIFY FRAMES")
    with (out_dir / f"{prefix}_ALL_TRIAL_MATRICES.txt").open("w", encoding="utf-8") as file:
        file.write(f"{heading}\nMethod: R_T_C = R_T_M @ T (notebook convention)\n\n")
        for row, matrix in zip(rows, matrices):
            file.write(f"Trial {row['trial']} [{row['source']}], "
                       f"distance={row['distance_m']} m, yaw={row['yaw_deg']} deg\n")
            file.write(np.array2string(matrix, precision=7, suppress_small=True) + "\n\n")

    with (out_dir / f"{prefix}_TRIAL_RESULTS.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["trial", "source", "distance_m", "yaw_deg", "computed_x_m", "computed_y_m", "computed_z_m",
                         "computed_qx", "computed_qy", "computed_qz", "computed_qw"])
        for row, matrix in zip(rows, matrices):
            q = Rotation.from_matrix(matrix[:3, :3]).as_quat()
            writer.writerow([row["trial"], row["source"], row["distance_m"], row["yaw_deg"],
                             *[f"{value:.9f}" for value in matrix[:3, 3]],
                             *[f"{value:.9f}" for value in q]])

    summary = (
        f"{heading}\n\n"
        f"Formula (exactly as requested): R_T_C = R_T_M @ T\n"
        f"Rows: {len(rows)}, measured: {source_counts['MEASURED']}, simulated: {source_counts['SIMULATED']}\n"
        f"Tag center height: {TAG_CENTER_HEIGHT_M} m, robot center: {ROBOT_CENTER_HEIGHT_M} m\n"
        f"Height difference: {HEIGHT_DIFFERENCE_M:.2f} m\n\n"
        f"AVERAGE MATRIX:\n{np.array2string(average, precision=9, suppress_small=True)}\n\n"
        f"Average translation xyz (meters): {np.array2string(average[:3, 3], precision=9)}\n"
        f"Average quaternion xyzw: {np.array2string(quaternion, precision=9)}\n"
        f"Translation RMS spread (m): {pos_rmse:.6f}\n"
        f"Rotation RMS spread (degrees): {angle_rmse:.6f}\n\n"
        "IMPORTANT: With raw `tf2_echo camera 1` output, T is ^C T_M. "
        "The requested direct product is a notebook-convention matrix, "
        "not a validated ROS TF ^R T_C for Part 2.\n"
    )
    (out_dir / f"{prefix}_SUMMARY.txt").write_text(summary, encoding="utf-8")

    cmd = (
        "# Visualization only; isolated frame names to avoid active ROS TF conflicts.\n"
        "ros2 run tf2_ros static_transform_publisher \\\n"
        f"  --x {average[0, 3]:.9f} --y {average[1, 3]:.9f} --z {average[2, 3]:.9f} \\\n"
        f"  --qx {quaternion[0]:.9f} --qy {quaternion[1]:.9f} "
        f"--qz {quaternion[2]:.9f} --qw {quaternion[3]:.9f} \\\n"
        f"  --frame-id robot_notebook_{prefix.lower()} "
        f"--child-frame-id camera_notebook_{prefix.lower()}\n"
    )
    (out_dir / f"{prefix}_RVIZ_TEST_COMMAND.txt").write_text(cmd, encoding="utf-8")
    return summary


def main():
    parser = argparse.ArgumentParser(description="Lab 5 notebook-style TF averaging: R_T_M @ T")
    parser.add_argument("--input", type=Path, default=EXAMPLE_CSV,
                        help="CSV path; default is bundled 10-trial demo")
    parser.add_argument("--output-dir", type=Path, default=ROOT,
                        help="directory to save output files")
    args = parser.parse_args()

    rows = load_csv(args.input)
    matrices = []
    for row in rows:
        R_T_M = make_R_T_M(float(row["distance_m"]), float(row["yaw_deg"]))
        T = make_T_from_tf(row)
        c = R_T_M @ T  # requested notebook method ONLY
        matrices.append(c)

    average, pos_rmse, angle_rmse = average_matrices(matrices)
    prefix = "DEMO" if any(r["source"].strip().upper() == "SIMULATED" for r in rows) else "REAL"
    summary = save_outputs(args.output_dir, prefix, rows, matrices, average, pos_rmse, angle_rmse)
    print(summary)
    print(f"Saved outputs in: {args.output_dir.resolve()}")


if __name__ == "__main__":
    main()
