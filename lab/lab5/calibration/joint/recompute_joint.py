"""Re-fit the five recorded placements used for 'joint' in the November 17 maze."""
import csv
import json
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

FOLDER = Path(__file__).resolve().parent
sys.path.insert(0, str(FOLDER.parents[1] / "src" / "my_package"))
from my_package.lab5_joint_calibration import base_pose, fit, make_transform


def main():
    inputs = FOLDER / "inputs"
    selection = json.loads((inputs / "selected_fit.json").read_text(encoding="utf-8"))
    with (inputs / "samples.csv").open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    by_stamp = {row["tf_stamp_ns"]: row for row in rows}
    if len(by_stamp) != len(rows):
        raise ValueError("Duplicate TF timestamp in samples.csv")

    pairs = []
    tf_fields = ("tx", "ty", "tz", "qx", "qy", "qz", "qw")
    pose_fields = ("robot_x_m", "robot_y_m", "robot_yaw_deg")
    for group in selection["groups"]:
        frames = [by_stamp[stamp] for stamp in group["tf_stamp_ns"]]
        observed_poses = {tuple(float(row[key]) for key in pose_fields) for row in frames}
        if ({int(row["pose"]) for row in frames} != {group["pose_id"]}
                or observed_poses != {tuple(group["recorded_x_y_yaw_m_m_deg"])}):
            raise ValueError(f"Recorded placement does not match group {group['group']}")
        values = np.array([[float(row[key]) for key in tf_fields] for row in frames])
        mean_rotation = Rotation.from_quat(values[:, 3:]).mean().as_matrix()
        camera_to_tag = make_transform(mean_rotation, values[:, :3].mean(axis=0))
        robot_pose = base_pose(*group["used_x_y_yaw_m_m_deg"])
        pairs.append((robot_pose, camera_to_tag))
        print(f"Group {group['group']}: {len(frames)} frames")

    camera, tag = fit(pairs, np.array(selection["seed_R_T_C"]))
    archived = yaml.safe_load((FOLDER / "bench_joint.yaml").read_text(encoding="utf-8"))
    for name, result in [("R_T_C", camera), ("O_T_M", tag)]:
        np.testing.assert_allclose(result, archived[name], rtol=0, atol=2e-5)
        print(name, np.array2string(result, precision=8, suppress_small=True), sep="\n")


if __name__ == "__main__":
    main()
