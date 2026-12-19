"""Compare the November 13 front-of-tag placements to the November 14 handoff photo."""

import csv
import itertools
import json
from contextlib import ExitStack
from dataclasses import dataclass

import numpy as np

import part13_pose_combinations as lab


PHOTO = lab.SESSION / "R_T_C_matrix.npy"
OUT = lab.PROJECT / "output/photo_comparison"
CRITERIA = {"combined": "1米综合", "position": "平移优先", "orientation": "旋转优先"}
RULES = {"inverse": "求逆", "direct": "不求逆"}
BASE = list(lab.POSE_IDS)
PLACEMENT_FIELDS = [f"{p}号_{x}" for p in BASE for x in ("x_m", "y_m", "转角_deg")]
CASE_FIELDS = [
    "六组总表对应编号", "从1米线前后反向的组", "左右反向的组", "转角反向的组",
    "距照片_平移cm", "距照片_旋转deg", "1米综合差_cm",
    "组间位置RMS_cm", "组间旋转RMS_deg", *lab.MATRIX_COLUMNS, *PLACEMENT_FIELDS, "不同摆位数",
]


def fmt(x):
    return f"{x:.10f}"


def listed(ids):
    return "、".join(str(int(x)) for x in ids) or "无"


def compare(t, rot, reference):
    position = 100 * np.linalg.norm(t - reference[:3, 3], axis=-1)
    angle = lab.rotation_distances(np.einsum("...ij,ij->...", rot, reference[:3, :3]))
    # A rotation of a point 100 cm from the axis moves it by 200*sin(theta/2) cm.
    chord = 200 * np.sin(np.radians(angle) / 2)
    return position, angle, np.hypot(position, chord)


@dataclass
class Cases:
    keep: list
    idx: np.ndarray
    t: np.ndarray
    r: np.ndarray
    dt: np.ndarray
    da: np.ndarray
    score: np.ndarray
    rp: np.ndarray
    ra: np.ndarray

    def best(self, criterion, allowed=None):
        priority = {
            "position": (self.dt, self.da),
            "orientation": (self.da, self.dt),
            "combined": (self.score, self.dt, self.da),
        }[criterion]
        rows = np.arange(len(self.idx)) if allowed is None else np.flatnonzero(allowed)
        for column in priority:
            rows = rows[np.abs(column[rows] - column[rows].min()) < 1e-8]
        tied = rows.copy()
        for column in (self.rp, self.ra):
            rows = rows[np.abs(column[rows] - column[rows].min()) < 1e-8]
        return int(rows[0]), tied


class Search:
    def __init__(self, poses, rule, ref):
        self.rule = rule
        self.ref = ref
        options = [lab.options_for_pose(p, rule) for p in poses]
        self.groups = [[o for o in group if o.xyz_yaw[0] < 0] for group in options]
        self.choices = np.array(list(itertools.product(*(range(len(g)) for g in self.groups))))
        self.by_choice = {tuple(row): i for i, row in enumerate(self.choices)}
        self.ids = np.ones(len(self.choices), dtype=int)
        self.t = self.collect("translation")
        self.r = self.collect("rotation")
        self.flips = self.collect("flips")
        self.placements = self.collect("xyz_yaw")
        for j, g in enumerate(options):
            source_idx = [i for i, o in enumerate(g) if o.xyz_yaw[0] < 0]
            self.ids += np.asarray(source_idx)[self.choices[:, j]] * int(np.prod([len(h) for h in options[j+1:]]))
        assert self.choices.shape == (512, 6) and len(set(self.ids)) == 512

    def collect(self, field):
        return np.stack([np.array([getattr(o, field) for o in g])[idx]
                         for g, idx in zip(self.groups, self.choices.T)], axis=1)

    def subset(self, drop):
        keep = [i for i in range(6) if i not in drop]
        # Drop variables disappear; pin their unused choice to zero to enumerate once.
        idx = np.flatnonzero((self.choices[:, list(drop)] == 0).all(axis=1))
        assert len(idx) == np.prod([len(self.groups[j]) for j in keep])
        t = self.t[idx][:, keep, :]
        r = self.r[idx][:, keep, :, :]
        avg_t = t.mean(axis=1)
        avg_r = lab.mean_rotation(r.mean(axis=1))
        rp = 100 * np.sqrt(np.mean(np.sum((t - avg_t[:, None, :])**2, axis=-1), axis=1))
        angles = lab.rotation_distances(np.einsum("nij,nkij->nk", avg_r, r))
        ra = np.sqrt(np.mean(angles**2, axis=1))
        dt, da, score = compare(avg_t, avg_r, self.ref)
        return Cases(keep, idx, avg_t, avg_r, dt, da, score, rp, ra)

    def same_placements(self, full_index, drop, cases):
        choices = self.choices[full_index].copy()
        choices[list(drop)] = 0
        target = self.by_choice[tuple(choices)]
        return int(np.flatnonzero(cases.idx == target).item())

    def distinct(self, c):
        return np.array([len({tuple(v) for v in row}) == len(c.keep)
                         for row in self.placements[c.idx][:, c.keep, :]])

    def summary(self, c, i):
        full = c.idx[i]
        return {
            "id": int(self.ids[full]),
            "flip": [[BASE[j] for j in c.keep if self.flips[full, j, k]] for k in (1, 2, 3)],
            "poses": [self.placements[full, j].tolist() if j in c.keep else None for j in range(6)],
            "distinct": len({tuple(self.placements[full, j]) for j in c.keep}),
            "dt": float(c.dt[i]), "da": float(c.da[i]), "score": float(c.score[i]),
            "rp": float(c.rp[i]), "ra": float(c.ra[i]),
            "T": lab.homogeneous(c.r[i], c.t[i]).tolist(),
        }

    def table_row(self, s):
        return [
            s["id"], *map(listed, s["flip"]), *map(fmt, [s[k] for k in ("dt", "da", "score", "rp", "ra")]),
            *map(fmt, np.asarray(s["T"]).flat),
            *(v for p in s["poses"] for v in (p or ("", "", ""))),
            s["distinct"],
        ]


def individual_errors(search, six, full_winners, writer):
    report = []
    for j, group in enumerate(search.groups):
        dt, da, score = compare(
            np.stack([o.translation for o in group]), np.stack([o.rotation for o in group]), search.ref)
        chosen = {c: int(search.choices[index, j]) for c, index in full_winners.items()}
        for i, o in enumerate(group):
            writer.writerow([
                RULES[search.rule], BASE[j], *o.xyz_yaw, *map(int, o.flips[1:]),
                int(i == chosen["combined"]), int(i == chosen["position"]),
                int(i == 0), fmt(dt[i]), fmt(da[i]), fmt(score[i]),
                fmt(o.within_position_cm), fmt(o.within_rotation_deg),
                *map(fmt, lab.homogeneous(o.rotation, o.translation).flat),
            ])
        i = chosen["combined"]
        baseline = six.idx[full_winners["combined"]]
        residual_pos = 100 * np.linalg.norm(search.t[baseline, j] - six.t[full_winners["combined"]])
        residual_rot = lab.rotation_distances(np.sum(search.r[baseline, j] * six.r[full_winners["combined"]]))
        report.append({
            "pose": BASE[j], "dt": float(dt[i]), "da": float(da[i]), "score": float(score[i]),
            "min_dt": float(dt.min()), "min_da": float(da.min()),
            "min_score": float(score.min()), "delta_to_mean": [float(residual_pos), float(residual_rot)],
            "as_recorded": [float(dt[0]), float(da[0])],
            "position_winner": [float(dt[chosen["position"]]), float(da[chosen["position"]])],
        })
    return report


def calculate(poses, mode, ref, all_writer, groups_writer, deletion_writer):
    search = Search(poses, mode, ref)
    six = search.subset(())
    winners = {criterion: six.best(criterion)[0] for criterion in CRITERIA}
    saved = {"six": {}, "deletions": {}, "baseline": search.summary(six, 0)}
    for criterion, i in winners.items():
        s = search.summary(six, i)
        s["equals"] = search.ids[six.idx[six.best(criterion)[1]]].tolist()
        saved["six"][criterion] = s
    saved["six_distinct"] = search.summary(six, six.best("combined", search.distinct(six))[0])
    saved["fixed_distances"] = search.summary(six, six.best("combined", ~search.flips[:, :, 1].any(axis=1))[0])
    saved["six_ties"] = [search.summary(six, i) for i in six.best("combined")[1]]
    for i in np.lexsort((search.ids, np.round(six.rp, 8), np.round(six.score, 8))):
        s = search.summary(six, i)
        all_writer.writerow([RULES[mode], *[int(i == winners[c]) for c in CRITERIA], *search.table_row(s)])
    saved["each"] = individual_errors(search, six, winners, groups_writer)

    for count in (1, 2):
        for drop in itertools.combinations(range(6), count):
            c = search.subset(drop)
            name = ",".join(str(BASE[j]) for j in drop)
            saved["deletions"][name] = {}
            distinct = search.distinct(c)
            for criterion, full_index in winners.items():
                unchanged = search.same_placements(full_index, drop, c)
                optimized, ties = c.best(criterion)
                unique_best, unique_ties = c.best(criterion, distinct)
                for how, i, strategy, total, n_ties in (
                    ("fixed", unchanged, "保持六组最优摆法", 1, ""),
                    ("free", optimized, "重新枚举剩余摆法", len(c.idx), len(ties)),
                    ("distinct", unique_best, "重新枚举且剩余摆位互异", int(distinct.sum()), len(unique_ties)),
                ):
                    s = search.summary(c, i)
                    saved["deletions"][name][criterion + "_" + how] = s
                    deletion_writer.writerow([
                        RULES[mode], listed([BASE[j] for j in drop]), len(c.keep),
                        CRITERIA[criterion], strategy, total, n_ties,
                        *search.table_row(s),
                    ])
            # All changes are conditional on chosen placements; re-optimization cannot worsen the objective.
            for criterion, metric in (("combined", "score"), ("position", "dt"), ("orientation", "da")):
                s = saved["deletions"][name]
                assert s[criterion+"_free"][metric] <= s[criterion+"_fixed"][metric]+1e-8
    return saved


def main():
    poses = lab.load_poses()
    ref = np.load(PHOTO, allow_pickle=False)
    # Matrix transcribed from the visible six-decimal numbers in IMG_20261114_122349.jpg.
    photo_print = np.array([[.127422, .029193, .991419, -.043046],
                            [-.991779, -.008063, .127705, -.009538],
                            [.011722, -.999541, .027925, .183534],
                            [0., 0., 0., 1.]])
    np.testing.assert_allclose(ref, photo_print, atol=5.01e-7, rtol=0)
    OUT.mkdir(parents=True, exist_ok=True)
    with ExitStack() as stack:
        def writer(name, fields):
            stream = stack.enter_context((OUT / name).open("w", newline="", encoding="utf-8-sig"))
            wr = csv.writer(stream)
            wr.writerow(fields)
            return wr
        six_writer = writer("six_poses.csv", [
            "TF算法", "综合代表", "平移代表", "旋转代表", *CASE_FIELDS])
        per_writer = writer("per_pose.csv", [
            "TF算法", "摆位", "x_m", "y_m", "转角_deg", "从1米线前后反向", "左右反向", "转角反向",
            "六组综合方案采用", "六组平移方案采用", "现场原记录",
            "距照片_平移cm", "距照片_旋转deg", "1米综合差_cm", "20帧组内位置RMS_cm",
            "20帧组内旋转RMS_deg", *lab.MATRIX_COLUMNS])
        drop_writer = writer("deletions.csv", [
            "TF算法", "删除摆位", "保留组数", "选择准则", "是否重选符号", "比较的摆法数", "同等最优数",
            *CASE_FIELDS])
        result = {m: calculate(poses, m, ref, six_writer, per_writer, drop_writer) for m in RULES}
        result["photo"] = ref.tolist()
    (OUT / "part13_photo_results.json").write_text(
        json.dumps(result, ensure_ascii=False, allow_nan=False), encoding="utf-8")
    for m in RULES:
        a = result[m]
        print(m, "full")
        for k, v in a["six"].items():
            print(k, v["id"], v["equals"], v["flip"], np.round([v["dt"],v["da"],v["score"],v["rp"],v["ra"]],3))
        print("pose, pos/angle/score, min_pos/min_angle/min_score")
        for v in a["each"]:
            print(v["pose"], np.round([v[k] for k in ("dt","da","score","min_dt","min_da","min_score")],2))
        print("drop, fixed dt/angle, free dt/angle/score/pt/ang_spread, pure_translation dt/ang")
        for loss, choices in a["deletions"].items():
            if "," in loss:
                continue
            print(loss, np.round([choices[method][k] for method, cols in [
                ("combined_fixed",("dt","da")), ("combined_free",("dt","da","score","rp","ra")),
                ("position_free",("dt","da"))] for k in cols],3),
                choices["combined_free"]["flip"])
        for criterion, metric in (("combined","score"),("position","dt"),("orientation","da")):
            pairs = [(k, v[criterion+"_free"]) for k, v in a["deletions"].items() if "," in k]
            k, v = min(pairs, key=lambda entry: (round(entry[1][metric], 8), entry[1]["dt"]))
            print("two removed", criterion, k, np.round([v["dt"],v["da"],v["score"]],3), v["flip"])


if __name__ == "__main__":
    main()
