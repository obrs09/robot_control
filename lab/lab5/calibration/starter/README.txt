Lab 5 Part 1 — ROS 2 Humble head-eye calibration helper
==========================================================

Files:
  lab5_apriltag_params.yaml  AprilTag detector settings, ID 1, tag36h11.
  head_eye_samples_TEMPLATE.csv  Empty table to fill with 5–10 matched poses.
  head_eye_average.py  Estimates the static base_link -> camera transform.

BEFORE RUNNING
- Camera intrinsics must match the actual robot-mounted camera at its active resolution.
- Check the physically measured AprilTag coded-square edge. 0.144 m is an example.
- Choose a world frame O: often an odom frame initialized while the robot is at a
  known measured position/orientation. All poses must be in that same frame.
- Measure the fixed marker transform O_T_M (full x,y,z position AND quaternion).
  This must be known independently of the camera mount you are estimating.
- Use matching ROS TF frame conventions and meters for all poses.

SAMPLE ROWS
For EACH stable robot pose, record the following at the same time:
    ros2 run tf2_ros tf2_echo odom base_link
        -> O_T_R: translation and quaternion (or_x,...,or_qw)
    ros2 run tf2_ros tf2_echo camera tag_1
        -> C_T_M: translation and quaternion (cm_x,...,cm_qw)
The camera parent frame MUST be the AprilTag detection's true image header frame.
The robot frame may differ from base_link; adapt as needed.

CSV columns:
 sample,or_x,or_y,or_z,or_qx,or_qy,or_qz,or_qw,cm_x,cm_y,cm_z,cm_qx,cm_qy,cm_qz,cm_qw

INSTALL REQUIREMENTS (if missing):
    sudo apt install python3-numpy python3-scipy

RUN (replace the seven example marker-pose values with REAL measured values):
    python3 head_eye_average.py --csv head_eye_samples.csv \
        --marker-pose X Y Z QX QY QZ QW

The script computes each:
    R_T_C = inverse(O_T_R) @ O_T_M @ inverse(C_T_M)
and averages translation and rotation separately using a valid rotation mean.
It reports the final 4x4 matrix, quaternion, RMS residuals, and a ROS static TF
command. Copy the command to a terminal after adapting the camera frame ID.

IMPORTANT: An odom trace and tag detections, without a measured world-to-tag
transform (or equivalent independently measured robot-to-tag geometry), are
NOT enough to uniquely calculate the robot camera mount. Avoid circular
calibration: do not use the unknown mount to 'measure' the marker pose.
