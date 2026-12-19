#!/usr/bin/env python3
"""Calculate and save the Lab 5 R_T_C matrix using the notebook method.

Uses exactly the requested calculation:
    R_T_C = R_T_M @ T
where T is assembled from the AprilTag 1 translation and quaternion.

IMPORTANT: In ROS TF, tf2_echo camera 1 gives camera_T_tag. The standard
robot_T_camera calculation would instead use R_T_M @ inv(camera_T_tag).
This script deliberately preserves the earlier notebook convention requested.
"""
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

# AprilTag is 1.0 m in front of robot center and 0.08 m higher.
R_T_M = np.array([
    [ 0.0, 0.0, -1.0, 1.00],
    [-1.0, 0.0,  0.0, 0.00],
    [ 0.0, 1.0,  0.0, 0.08],
    [ 0.0, 0.0,  0.0, 1.00],
])

# Latest measured AprilTag 1 pose (tf2_echo camera 1).
translation = np.array([
    -0.0035511443011333674,
     0.13785711709797724,
     1.0046780966857596,
])
quaternion_xyzw = np.array([
    -0.9955271714127882,
    -0.009414531462152442,
     0.09400090875861686,
    -0.0009201786539995749,
])

# Transform built from the measured translation and quaternion.
T = np.eye(4)
T[:3, :3] = Rotation.from_quat(quaternion_xyzw).as_matrix()
T[:3, 3] = translation

# Requested notebook multiplication.
R_T_C = R_T_M @ T
R_T_C_translation = R_T_C[:3, 3]
R_T_C_quaternion = Rotation.from_matrix(R_T_C[:3, :3]).as_quat()

# Save next to this script so it works from any current directory.
out_dir = Path(__file__).resolve().parent
np.savetxt(out_dir / "R_T_C_matrix.txt", R_T_C, fmt="%.6f")
np.save(out_dir / "R_T_C_matrix.npy", R_T_C)

with (out_dir / "R_T_C_result.txt").open("w", encoding="utf-8") as f:
    f.write("Lab 5 AprilTag 1 - notebook multiplication R_T_C = R_T_M @ T\n")
    f.write("R_T_C (4x4):\n")
    f.write(np.array2string(R_T_C, precision=6, suppress_small=True) + "\n")
    f.write("Translation (m) [x, y, z]:\n")
    f.write(np.array2string(R_T_C_translation, precision=6) + "\n")
    f.write("Quaternion (xyzw):\n")
    f.write(np.array2string(R_T_C_quaternion, precision=6) + "\n")
    f.write("NOTE: This is the user's notebook multiplication, not the standard ROS TF camera-in-robot transform.\n")

print("R_T_C =")
print(np.array2string(R_T_C, precision=6, suppress_small=True))
print("Translation [x, y, z] (m):", np.round(R_T_C_translation, 6))
print("Quaternion [x, y, z, w]:", np.round(R_T_C_quaternion, 6))
print("Saved:")
for name in ("R_T_C_matrix.txt", "R_T_C_matrix.npy", "R_T_C_result.txt"):
    print(" -", out_dir / name)
