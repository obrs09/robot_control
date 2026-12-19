"""Select four recorded classic placements by their combined mean, then add the handoff."""
import csv
import itertools
import json
import re
import sys

import numpy as np

sys.dont_write_bytecode = True
import part13_pose_combinations as lab
from part13_photo_compare import compare

inputs = lab.SESSION
photo = np.load(inputs / "R_T_C_matrix.npy", allow_pickle=False)
photo_pose = (-1., 0., 0.)
out = lab.PROJECT / "output"
out.mkdir(parents=True, exist_ok=True)
poses = lab.load_poses()
raw = lab.read_rows(lab.SAMPLES)
previous = lab.read_rows(inputs / "deletions.csv")
doc = (inputs / "1m_0").read_text(encoding="utf-8").split("---")[-1]
assert "frame_id: camera" in doc and "child_frame_id: '1'" in doc
photo_tf = [float(n) for n in re.findall(r"(?m)^\s*[xyzw]:\s*([-+.\deE]+)\s*$",doc.split("translation:")[1])]
photo_stamp = [int(re.search(r"(?m)^\s*"+k+r":\s*(\d+)\s*$",doc).group(1)) for k in ("sec","nanosec")]
dphoto = lab.homogeneous(lab.rotation_from_quaternion(np.array(photo_tf[3:])),photo_tf[:3])
np.testing.assert_allclose(lab.homogeneous(lab.TAG_AXES,[1.,0.,.10]) @ dphoto, photo, atol=1e-14,rtol=0)
assert np.allclose(np.round(photo,6), [[.127422,.029193,.991419,-.043046],[-.991779,-.008063,.127705,-.009538],[.011722,-.999541,.027925,.183534],[0,0,0,1]])


def mean_transform(mats):
    arr=np.array(mats)
    return lab.homogeneous(lab.mean_rotation(arr[:,:3,:3].mean(axis=0)),arr[:,:3,3].mean(axis=0))


def stats(m):
    return [float(v) for v in compare(m[:3,3],m[:3,:3],photo)]


def pack_case(ids, options):
    inputs=[lab.homogeneous(o.rotation,o.translation) for o in options]
    poses_used=[o.xyz_yaw for o in options]
    four=mean_transform(inputs)
    five=mean_transform([*inputs,photo])
    np.testing.assert_allclose(five[:3,3]-photo[:3,3],.8*(four[:3,3]-photo[:3,3]),atol=1e-15)
    # Independent quaternion chordal mean, using the principal eigenvector.
    from_q = quat_mean(np.array([*inputs,photo])[:,:3,:3])
    np.testing.assert_allclose(from_q,five[:3,:3],rtol=0,atol=2e-14)
    dpos=np.linalg.norm(np.array(inputs)[:,:3,3]-four[:3,3],axis=1)*100
    drot=lab.rotation_distances(np.einsum("ij,nij->n",four[:3,:3],np.array(inputs)[:,:3,:3]))
    return dict(ids=list(ids),used=poses_used,four=four.tolist(),five=five.tolist(),
                s4=stats(four),s5=stats(five),n4=len(set(poses_used)),n5=len(set([*poses_used,photo_pose])),
                rms=[float(np.sqrt(np.mean(dpos**2))),float(np.sqrt(np.mean(drot**2)))],
                unchanged=all(not any(o.flips) for o in options))


def quat_mean(rotations):
    qs=[]
    for r in rotations:
        # Davenport's 4x4 symmetric matrix, largest eigenvector in xyzw order.
        a=r
        K=np.array([
          [a[0,0]-a[1,1]-a[2,2], a[0,1]+a[1,0], a[0,2]+a[2,0], a[2,1]-a[1,2]],
          [a[0,1]+a[1,0], a[1,1]-a[0,0]-a[2,2], a[1,2]+a[2,1], a[0,2]-a[2,0]],
          [a[0,2]+a[2,0], a[1,2]+a[2,1], a[2,2]-a[0,0]-a[1,1], a[1,0]-a[0,1]],
          [a[2,1]-a[1,2], a[0,2]-a[2,0], a[1,0]-a[0,1], np.trace(a)]])
        qs.append(np.linalg.eigh(K)[1][:,-1])
    return lab.rotation_from_quaternion(np.linalg.eigh(np.array(qs).T @ np.array(qs))[1][:,-1])


def closest(cases):
    remaining=cases
    for metric in [lambda c:c["s4"][2],lambda c:c["s4"][0],lambda c:c["s4"][1]]:
        low=min(map(metric,remaining))
        remaining=[c for c in remaining if abs(metric(c)-low)<1e-8]
    return min(remaining,key=lambda c:(round(c["rms"][0],9),round(c["rms"][1],9),c["ids"],c["used"])),len(remaining)


def selected_groups(case,rule):
    result=[]
    for n,used in zip(case["ids"],case["used"]):
        p=next(p for p in poses if p.number==n)
        rt=lab.robot_tag(*used)
        frames=rt @ (np.linalg.inv(p.tf) if rule=="inverse" else p.tf)
        group_mean=mean_transform(frames)
        matches=[r for r in raw if int(r["pose"])==n]
        assert len(matches)==len(frames)==20
        for d,x in zip(p.tf,frames):
            if rule=="inverse":
                np.testing.assert_allclose(x@d,rt,atol=2e-14,rtol=0)
        individual=[dict(sec=int(r["tf_sec"]),ns=int(r["tf_nanosec"]),
                         raw=[float(r["tag_C_"+s]) for s in ("x","y","z","qx","qy","qz","qw")],
                         mat=m.tolist()) for r,m in zip(matches,frames)]
        result.append(dict(id=n,recorded=[p.x,p.y,p.yaw],used=used,frames=individual,
                           mat=group_mean.tolist(),diff=stats(group_mean),observed=mean_transform(p.tf).tolist()))
    np.testing.assert_allclose(mean_transform([np.array(g["mat"]) for g in result]),case["four"],rtol=0,atol=2e-14)
    return result


report={"photo":photo.tolist(),"photo_pose":photo_pose,"photo_tf":photo_tf,"photo_stamp":photo_stamp,"modes":{},
        "allRaw":[dict(id=int(r["pose"]),sec=int(r["tf_sec"]),ns=int(r["tf_nanosec"]),
             recorded=[float(r["robot_O_"+s]) for s in ("x","y","yaw_deg")],
             raw=[float(r["tag_C_"+s]) for s in ("x","y","z","qx","qy","qz","qw")]) for r in raw]}
for rule,cn in [("inverse","求逆"),("direct","不求逆")]:
    options={p.number:[v for v in lab.options_for_pose(p,rule) if v.xyz_yaw[0]<0] for p in poses}
    all_cases=[]
    rankings=[]
    for ids in itertools.combinations(lab.POSE_IDS,4):
        cases=[pack_case(ids,vs) for vs in itertools.product(*(options[n] for n in ids))]
        all_cases.extend(cases)
        best,ties=closest(cases)
        discard=set(lab.POSE_IDS)-set(ids)
        table_row,=(r for r in previous if r["TF算法"]==cn and r["选择准则"]=="1米综合" and
                    r["是否重选符号"]=="重新枚举剩余摆法" and set(map(int,r["删除摆位"].split("、")))==discard)
        np.testing.assert_allclose(best["s4"],[float(table_row[k]) for k in ("距照片_平移cm","距照片_旋转deg","1米综合差_cm")],atol=7e-9,rtol=0)
        np.testing.assert_allclose(best["four"],np.array([float(table_row[k]) for k in lab.MATRIX_COLUMNS]).reshape(4,4),atol=1e-8,rtol=0)
        rankings.append({"best":best,"ties":ties,"tested":len(cases)})
    rankings.sort(key=lambda c:c["best"]["s4"][2])
    assert len(rankings)==15
    policies={"closest":all_cases,"fourDistinct":[c for c in all_cases if c["n4"]==4],
              "fiveDistinct":[c for c in all_cases if c["n5"]==5],"asRecorded":[c for c in all_cases if c["unchanged"]]}
    results={}
    for label,pool in policies.items():
        win,ties=closest(pool)
        results[label]={"case":win,"ties":ties,"tested":len(pool)}
        print(rule,label,win["ids"],win["used"],"N",len(pool),"tie",ties,"metrics4",win["s4"],"metrics5",win["s5"])
    winner=results["closest"]["case"]
    groups=selected_groups(winner,rule)
    report["modes"][rule]={"summary":results,"ranks":rankings,
             "groups":[{k:v for k,v in g.items() if k!="frames"} for g in groups]}
    if rule=="inverse":
        report["primary"]=groups
        alt=results["fiveDistinct"]["case"]
        altgroups=selected_groups(alt,"inverse")
        report["fiveDistinctGroups"]=[{k:v for k,v in g.items() if k!="frames"} for g in altgroups]
        for name,key in [("R_T_C_four_measured.npy","four"),("R_T_C_four_plus_photo.npy","five")]:
            np.save(out/name,np.array(winner[key]),allow_pickle=False)
        np.save(out/"R_T_C_four_plus_photo_five_distinct.npy",np.array(alt["five"]),allow_pickle=False)

g4,g5=[next(g for g in report["primary"] if g["id"]==n) for n in (4,5)]
report["g4g5_tag_difference_cm"]=float(np.linalg.norm(np.array(g4["observed"])[:3,3]-np.array(g5["observed"])[:3,3])*100)
assert len({(f["sec"],f["ns"]) for g in report["primary"] for f in g["frames"]})==80
(out/"data.json").write_text(json.dumps(report,allow_nan=False,ensure_ascii=False),encoding="utf-8")
print("primary four and five matrices",np.array(report["modes"]["inverse"]["summary"]["closest"]["case"]["four"]),np.array(report["modes"]["inverse"]["summary"]["closest"]["case"]["five"]),sep="\n")
print("distance between mean Tag observations of poses 4 and 5, cm",report["g4g5_tag_difference_cm"])
