"""Enumerate the November 13 classic Lab 5 placements against the recorded Tag 1 TF."""

import csv
import itertools
import json
import sqlite3
import struct
from dataclasses import dataclass
from pathlib import Path

import numpy as np


PROJECT = Path(__file__).resolve().parent
SESSION = PROJECT / "inputs"
SAMPLES = SESSION / "part13_classic_20261113_full_tf.csv"
OUT = PROJECT / "output/pose_combinations"
POSE_IDS = (1, 2, 3, 4, 5, 8)
S_X = -1.0
TAG_HEIGHT = 0.17
ROBOT_HEIGHT = 0.09
TAG_AXES = np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])
MATRIX_COLUMNS = [
    "r11", "r12", "r13", "tx_m", "r21", "r22", "r23", "ty_m",
    "r31", "r32", "r33", "tz_m", "m41", "m42", "m43", "m44",
]


def read_rows(file):
    with file.open(newline="", encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def bag_tag_samples():
    """Read camera -> 1 transforms from ROS 2's little-endian CDR TFMessage."""
    file = SESSION / "bags/classic_cal/classic_cal_0.db3"
    samples = {}
    with sqlite3.connect(file.as_uri() + "?mode=ro&immutable=1", uri=True) as db:
        for (blob,) in db.execute(
            "SELECT data FROM messages JOIN topics ON topics.id=messages.topic_id "
            "WHERE topics.name='/tf'"
        ):
            assert blob[:2] == b"\x00\x01"
            body = memoryview(blob)[4:]
            count, = struct.unpack_from("<I", body)
            offset = 4
            for _ in range(count):
                offset = (offset + 3) & ~3
                sec, nsec = struct.unpack_from("<iI", body, offset)
                offset += 8
                frames = []
                for _ in range(2):
                    offset = (offset + 3) & ~3
                    size, = struct.unpack_from("<I", body, offset)
                    offset += 4
                    frames.append(bytes(body[offset:offset + size - 1]).decode())
                    offset += size
                offset = (offset + 7) & ~7
                tf = struct.unpack_from("<7d", body, offset)
                offset += 56
                if frames == ["camera", "1"]:
                    key = (sec, nsec)
                    if key in samples:
                        assert samples[key] == tf
                    samples[key] = tf
    return samples


def rotation_from_quaternion(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])


def rotation_z(degrees):
    angle = np.radians(degrees)
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def mean_rotation(matrix_mean):
    """Project the arithmetic mean onto SO(3), as in the field collector."""
    u, _, vt = np.linalg.svd(matrix_mean)
    u[..., :, -1] *= np.sign(np.linalg.det(u @ vt))[..., None]
    return u @ vt


def rotation_distances(traces):
    return np.degrees(np.arccos(np.clip((traces - 1.) / 2., -1., 1.)))


def homogeneous(rotation, translation):
    out = np.eye(4)
    out[:3, :3] = rotation
    out[:3, 3] = translation
    return out


def robot_tag(x, y, yaw):
    world_to_robot_axes = rotation_z(-yaw)
    return homogeneous(
        world_to_robot_axes @ TAG_AXES,
        world_to_robot_axes @ [-x, -y, TAG_HEIGHT - ROBOT_HEIGHT],
    )


@dataclass
class Pose:
    number: int
    x: float
    y: float
    yaw: float
    tf: np.ndarray
    logged_camera_xyz: np.ndarray


def load_poses():
    rows = read_rows(SAMPLES)
    original = read_rows(SESSION / "classic/head_eye_samples.csv")
    keys = lambda r: (int(r["tf_sec"]), int(r["tf_nanosec"]))
    raw = {keys(r): r for r in original}
    recorded = bag_tag_samples()
    assert len(rows) == len(original) == len(raw) == 120
    assert set(raw) == {keys(r) for r in rows}
    for row in rows:
        for name, value in raw[keys(row)].items():
            assert float(row[name]) == float(value)
        values = [float(row["tag_C_" + s]) for s in ("x", "y", "z", "qx", "qy", "qz", "qw")]
        np.testing.assert_allclose(recorded[keys(row)], values, rtol=0, atol=1e-14)
    poses = []
    for number in POSE_IDS:
        group = [r for r in rows if int(r["pose"]) == number]
        assert len(group) == 20
        xy_yaw = {tuple(float(r["robot_O_" + s]) for s in ("x", "y", "yaw_deg")) for r in group}
        assert len(xy_yaw) == 1
        frames = [np.array(recorded[keys(r)]) for r in group]
        matrices = np.stack([homogeneous(rotation_from_quaternion(f[3:]), f[:3]) for f in frames])
        logged = np.array([[float(r["camera_R_" + s]) for s in "xyz"] for r in group])
        poses.append(Pose(number, *xy_yaw.pop(), matrices, logged))
    print(f"Matched 120/120 frame stamps and components to camera -> 1 in the original bag ({len(recorded)} different Tag stamps).")
    return poses


@dataclass
class Option:
    xyz_yaw: tuple
    flips: tuple
    translation: np.ndarray
    rotation: np.ndarray
    within_position_cm: float
    within_rotation_deg: float


def options_for_pose(pose, method):
    transform = np.linalg.inv(pose.tf) if method == "inverse" else pose.tf
    options = []
    toggles = [
        (False, True),
        (False, True) if pose.x != S_X else (False,),
        (False, True) if pose.y else (False,),
        (False, True) if pose.yaw else (False,),
    ]
    for tag_side, step, lateral, turn in itertools.product(*toggles):
        x = 2*S_X - pose.x if step else pose.x
        if tag_side:
            x = -x
        y = -pose.y if lateral else pose.y
        yaw = -pose.yaw if turn else pose.yaw
        transforms = robot_tag(x, y, yaw) @ transform
        translations = transforms[:, :3, 3]
        rotations = transforms[:, :3, :3]
        avg_t = translations.mean(axis=0)
        avg_r = mean_rotation(rotations.mean(axis=0))
        position_rms = 100*np.sqrt(np.mean(np.sum((translations - avg_t)**2, axis=1)))
        traces = np.einsum("ij,kij->k", avg_r, rotations)
        rotation_rms = np.sqrt(np.mean(rotation_distances(traces)**2))
        options.append(Option((round(x, 12), y, yaw), (tag_side, step, lateral, turn),
                              avg_t, avg_r, position_rms, rotation_rms))
        if method == "inverse" and not any((tag_side, step, lateral, turn)):
            np.testing.assert_allclose(translations, pose.logged_camera_xyz, atol=4e-15, rtol=0)
    assert len({o.xyz_yaw for o in options}) == len(options)
    return options


def average_cases(option_lists):
    choices = np.array(list(itertools.product(*(range(len(p)) for p in option_lists))), dtype=int)
    t = np.stack([np.stack([o.translation for o in opts])[idx]
                  for opts, idx in zip(option_lists, choices.T)], axis=1)
    r = np.stack([np.stack([o.rotation for o in opts])[idx]
                  for opts, idx in zip(option_lists, choices.T)], axis=1)
    actual = np.stack([np.array([o.xyz_yaw for o in opts])[idx]
                      for opts, idx in zip(option_lists, choices.T)], axis=1)
    flipped = np.stack([np.array([o.flips for o in opts])[idx]
                       for opts, idx in zip(option_lists, choices.T)], axis=1)
    avg_t = t.mean(axis=1)
    avg_r = mean_rotation(r.mean(axis=1))
    pos_dist = 100*np.linalg.norm(t - avg_t[:, None, :], axis=2)
    rot_dist = rotation_distances(np.einsum("nij,nkij->nk", avg_r, r))
    rms_p = np.sqrt(np.mean(pos_dist**2, axis=1))
    rms_r = np.sqrt(np.mean(rot_dist**2, axis=1))
    front = (actual[:, :, 0] < 0).all(axis=1)
    plain_signs = ~flipped[:, :, 1].any(axis=1)
    assert (len(choices), np.sum(front), np.sum(plain_signs)) == (32768, 512, 2048)
    np.testing.assert_allclose(np.linalg.det(avg_r), 1., rtol=0, atol=3e-14)
    assert np.ptp(avg_t[:, 2]) < 1e-13
    return choices, actual, flipped, avg_t, avg_r, pos_dist, rot_dist, rms_p, rms_r, front, plain_signs


def flag_text(mask):
    return "|".join(str(i) for i, flag in zip(POSE_IDS, mask) if flag) or "none"


def number(value):
    return f"{value:.10f}"


def write_method(method, poses, case_writer, pose_writer):
    options = [options_for_pose(p, method) for p in poses]
    for pose, opts in zip(poses, options):
        for option in opts:
            pose_writer.writerow([
                method, pose.number, *option.xyz_yaw, *map(int, option.flips),
                number(option.within_position_cm), number(option.within_rotation_deg),
                *map(number, homogeneous(option.rotation, option.translation).flat),
            ])
    choices, actual, flipped, t, r, pd, rd, rms_p, rms_r, front, plain = average_cases(options)
    idx = np.arange(len(choices))
    # The position RMSE in cm is the primary table sort within each side-of-wall group.
    order = np.lexsort((idx, rms_r.round(9), rms_p.round(9), ~front))
    names = ["tag_sign", "step", "y", "angle"]
    mask_text = [[flag_text(row[:, j]) for row in flipped] for j in range(4)]
    for i in order:
        flags = [flags_by_case[i] for flags_by_case in mask_text]
        case_writer.writerow([
            method, i + 1, int(front[i]), int(plain[i]), *flags,
            number(rms_p[i]), number(rms_r[i]), number(pd[i].max()), number(rd[i].max()),
            *map(number, homogeneous(r[i], t[i]).flat),
            *(f"{v:g}" for v in actual[i].flat),
        ])

    def best(mask, rotation_first=False):
        indices = np.flatnonzero(mask)
        first, tie = (rms_r, rms_p) if rotation_first else (rms_p, rms_r)
        minimum = np.min(first[indices])
        tied = indices[np.abs(first[indices] - minimum) < 1e-9]
        return int(tied[np.argmin(tie[tied])])

    def show(label, i):
        print(label, 'ID', i+1, 'xyz', t[i].round(8), 'P,A', round(rms_p[i], 6), round(rms_r[i], 6),
              'flip', dict(zip(names, [mask[i] for mask in mask_text])))
        print(homogeneous(r[i], t[i]).round(7))

    print("\n", method, "baseline and minima")
    show("as recorded", 0)
    for name, mask in [("front, absolute signs only", front & plain), ("front, all", front),
                       ("any side, absolute signs only", plain), ("any side, all", idx >= 0)]:
        i = best(mask)
        j = best(mask, rotation_first=True)
        print(name)
        show("min position", i)
        show("min rotation, then position", j)
        by_angle = sorted({round(v, 8) for v in rms_r[mask]})
        states = [best(mask & np.isclose(rms_r, a, atol=1e-8, rtol=0)) for a in by_angle]
        frontier = [s for s in states if not any(
            rms_r[v] < rms_r[s]-1e-8 and rms_p[v] <= rms_p[s]+1e-8 for v in states)]
        print("Pareto (id, rms cm, rms deg):", [(s+1, round(rms_p[s], 4), round(rms_r[s], 4)) for s in frontier])
    all_front_best = best(front)
    print("placement table for front min position\n", actual[all_front_best])
    print("between-pose individual position/angular distances for front min position",
          pd[all_front_best].round(3), rd[all_front_best].round(3))
    print("runner-ups front", [(i+1, round(rms_p[i], 4), round(rms_r[i], 4), [p[i] for p in mask_text])
                               for i in order[:7]])
    # Independently rebuild a sample of cases using scalar 4x4 frame chains.
    # This also checks composition and the order of the two rotation averages.
    selected = {0, len(choices) - 1, 1234, best(front), best(front, True), best(idx >= 0)}
    for i in selected:
        per_pose = []
        for pose, xy_yaw in zip(poses, actual[i]):
            x, y, yaw = xy_yaw
            otm = homogeneous(TAG_AXES, [0., 0., TAG_HEIGHT])
            otr = homogeneous(rotation_z(yaw), [x, y, ROBOT_HEIGHT])
            rtm = np.linalg.solve(otr, otm)
            frames = np.stack([np.linalg.solve(tf.T, rtm.T).T if method == "inverse" else rtm @ tf
                               for tf in pose.tf])
            avg = frames.mean(axis=0)
            per_pose.append(homogeneous(mean_rotation(avg[:3, :3]), avg[:3, 3]))
        avg = np.mean(per_pose, axis=0)
        np.testing.assert_allclose(mean_rotation(avg[:3, :3]), r[i], atol=1e-13, rtol=0)
        np.testing.assert_allclose(avg[:3, 3], t[i], atol=1e-13, rtol=0)
    if method == "inverse":
        yaml_text = (SESSION / "classic/head_eye_results.yaml").read_text()
        saved = {k.strip(): json.loads(v) for k, v in (
            line.split(":", 1) for line in yaml_text.splitlines() if ": [" in line)}
        np.testing.assert_allclose(t[0], saved["translation_xyz"], rtol=0, atol=5.1e-9)
        np.testing.assert_allclose(r[0].ravel(), saved["rotation_matrix_row_major"], rtol=0, atol=5.1e-9)
        # The observed relative camera rotation cancels the unknown fixed camera mount.
        world_cam = np.stack([opts[0].rotation for opts in options])
        world_cam = np.stack([rotation_z(p.yaw) @ rr for p, rr in zip(poses, world_cam)])
        rel = world_cam @ world_cam[0].T
        yaw = np.degrees(np.arctan2(rel[:, 1, 0]-rel[:, 0, 1], rel[:, 0, 0]+rel[:, 1, 1]))
        print("TF-estimated relative turns against placement 1:", yaw.round(3))


def main():
    poses = load_poses()
    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT / "all_combinations.csv").open("w", encoding="utf-8-sig", newline="") as all_file, (
        OUT / "per_pose.csv").open("w", encoding="utf-8-sig", newline="") as each_file:
        case_writer = csv.writer(all_file)
        pose_writer = csv.writer(each_file)
        case_writer.writerow([
            "tf_rule", "case_id_in_rule", "all_in_front_of_tag", "original_x_magnitudes_only",
            "x_tag_sign_flip_poses", "x_step_from_1m_flip_poses", "y_flip_poses", "yaw_flip_poses",
            "position_rms_cm", "rotation_rms_deg", "max_position_cm", "max_rotation_deg",
            *MATRIX_COLUMNS, *(f"pose{p}_{axis}" for p in POSE_IDS for axis in ("x_m", "y_m", "yaw_deg")),
        ])
        pose_writer.writerow([
            "tf_rule", "pose", "robot_x_m", "robot_y_m", "robot_yaw_deg", "x_tag_sign_flipped",
            "x_step_from_1m_flipped", "y_flipped", "yaw_flipped", "within_pose_position_rms_cm",
            "within_pose_rotation_rms_deg", *MATRIX_COLUMNS,
        ])
        for method in ("inverse", "direct"):
            write_method(method, poses, case_writer, pose_writer)


if __name__ == "__main__":
    main()
