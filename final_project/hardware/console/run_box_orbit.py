"""One supervised run for the surveyed 2.30 m course. No waypoint or wheel input.

Requires the matching experiment, surveyed starting pose and a free
console on the Pi. The server computes all motor commands from live odometry.
"""
import argparse
import cmath
import csv
import json
import math
import re
from pathlib import Path
import time
from urllib.request import build_opener, ProxyHandler, Request
from urllib.error import HTTPError


def turn_checkpoint(recording, counts, earlier=()):
    """Read consecutive stops, including the already joined tail if supplied."""
    folder = Path.home()/".local/state/lighting-console/experiments"
    path, = (p for p in folder.glob("*.csv") if p.name.startswith(recording+"_"))
    with path.open(encoding="utf-8-sig") as fp:
        data = list(csv.DictReader(fp))
    marks = [i for i,r in enumerate(data) if r["event"]=="marker"]
    if len(marks)!=2:
        raise ValueError("停车记录没有成对标记")
    samples = [r for r in data[marks[0]:] if r["row_type"]=="sample"]
    phases = list(dict.fromkeys(r["detour_phase"] for r in samples if r["detour_phase"] not in ("","起点")))
    expected = ["向外避让"]
    if len(earlier)==2:
        expected.extend(["沿外弧绕过","向原弧并回","对齐原弧","回到原弧"])
        if not any(r["detour_phase"]=="回到原弧" and r["detour_rejoined"]=="1"
                   and r["detour_finished"]=="0" and float(r["detour_length_cm"])==110. for r in samples):
            raise ValueError("未找到已并回原弧的记录")
    if (phases!=expected or not all(r["run_id"]==recording for r in samples)
            or {r["odom_epoch"] for r in samples}=={""} or len({r["odom_epoch"] for r in samples})!=1
            or any(r["near_bits"]!="0" or r["bump_drop_bits"]!="0" or r["overcurrent_bits"]!="0" or
                   any(r["cliff_"+k]!="0" for k in ("left","right","front_left","front_right")) for r in samples)
            or [r["reason"] for r in data if r["event"]=="orbit_stop"]!=
               (["底盘无进展"] if earlier else ["原地转动时平移过大"])
            or len(samples)<10 or any([int(r["encoder_left"]),int(r["encoder_right"])]!=counts
                                     for r in samples[-8:])):
        raise ValueError("停车记录或编码器不匹配")
    first,last=samples[0],samples[-1]
    if not (first["odom_x_mm"]==first["odom_y_mm"]=="0" and float(first["heading_deg"])==0):
        raise ValueError("无法确认原弧起点")
    ref = [0,0,90]
    if earlier:
        ref = turn_checkpoint(earlier[-1],[int(first["encoder_left"]),int(first["encoder_right"])],earlier[:-1])
    pos = complex(*ref[:2])+complex(int(last["odom_x_mm"]),int(last["odom_y_mm"]))*cmath.rect(1,math.radians(ref[2]))
    return [pos.real,pos.imag,ref[2]+float(last["heading_deg"])]


def initial_turn(rows, rid, counts, *, continuation=False):
    """Validate the measured start, partial pivot and final standstill only."""
    if [r["event"] for r in rows if r["event"]] != ["marker","drive_stop","release","marker","recording_end"]:
        raise ValueError("起步转向记录不完整或有其他停车事件")
    marks=[i for i,r in enumerate(rows) if r["event"]=="marker"]
    samples=[r for r in rows[marks[0]:] if r["row_type"]=="sample"]
    active=[r for r in samples if r["detour_phase"]]
    if (len(samples)<10 or not active or not any(r["detour_phase"]=="向外避让" for r in active)
            or len({r["odom_epoch"] for r in samples})!=1
            or any(r["run_id"]!=rid or r["experiment_id"]!=("orbit230_person_box_110b" if continuation else "orbit230_person_box_110") or
                   not r["odom_epoch"] or r["base_online"]!="1" or r["arc_guard"] or
                   any(r[k]!="0" for k in ("near_bits","bump_drop_bits","overcurrent_bits","cliff_left",
                       "cliff_right","cliff_front_left","cliff_front_right","wall","virtual_wall",
                       "charger_bits","stop_unconfirmed","dropped_events","missed_samples")) or
                   math.hypot(int(r["odom_x_mm"]),int(r["odom_y_mm"]))>12 for r in samples)
            or any(r["detour_phase"] not in ("起点","向外避让") or r["detour_failure"] or
                   [float(r[k]) for k in ("arc_radius_m","detour_near_cm","detour_far_cm",
                                          "detour_offset_cm","detour_length_cm")]!=[2.3,30,61,40,110]
                   or int(r["wheel_target_left_mm_s"])<0 or int(r["wheel_target_right_mm_s"])>0
                   for r in active)):
        raise ValueError("不符合已核对的原地右转记录")
    first,last=samples[0],samples[-1]
    if (any(float(first[k])!=0 for k in ("heading_deg","odom_x_mm","odom_y_mm")) or
            not -80<=float(last["heading_deg"])<=-10 or not last["last_zero_ack_s"] or
            any([int(r["encoder_left"]),int(r["encoder_right"])]!=counts or
                any(r[k]!="0" for k in ("wheel_cmd_left_mm_s","wheel_cmd_right_mm_s",
                    "wheel_sent_left_mm_s","wheel_sent_right_mm_s","zero_pending")) for r in samples[-8:])):
        raise ValueError("起步转向停车点不符")
    return [-int(last["odom_y_mm"]),int(last["odom_x_mm"]),90+float(last["heading_deg"])]


def stationary_reset(rows, old, new):
    """Corroborate a surveyed, unmoved position across one idle soft reset.

    This only permits a new trial after checking the physical pose again.
    No moving or interrupted drive is resumed across a lost encoder epoch.
    """
    if [r["event"] for r in rows if r["event"]] != ["release"]:
        raise ValueError("唤醒前后有其他操作")
    samples=[r for r in rows if r["row_type"]=="sample"]
    before=[r for r in samples if r["base_online"]=="1" and r["base_reset_count"]=="0"]
    after=[r for r in samples if r["base_online"]=="1" and r["base_reset_count"]=="1"]
    if (len(before)<100 or len(after)<20 or len(before)+len(after)!=sum(r["base_online"]=="1" for r in samples)
            or not any(r["base_link_state"]=="rebooting" for r in samples)
            or any(r["base_reset_marker"]!="soft_reset" for r in after)
            or float(before[-1]["monotonic_s"])>=float(after[0]["monotonic_s"])
            or before[-1]["odom_epoch"]==after[0]["odom_epoch"]
            or any(r["base_direction"] or r["detour_phase"] or r["stop_unconfirmed"]!="0"
                   or any(r[k] not in ("","0") for k in ("missed_samples","dropped_events","near_bits",
                      "bump_drop_bits","overcurrent_bits","charger_bits","wheel_target_left_mm_s",
                      "wheel_target_right_mm_s","wheel_cmd_left_mm_s","wheel_cmd_right_mm_s",
                      "wheel_sent_left_mm_s","wheel_sent_right_mm_s")) for r in samples)):
        raise ValueError("无法确认静置重启")
    for block,expected in ((before,old),(after,new)):
        if (len({r["odom_epoch"] for r in block})!=1 or any(r["arc_guard"] for r in block[-10:])
                or any([int(r["encoder_left"]),int(r["encoder_right"])]!=expected for r in block)):
            raise ValueError("车轮计数发生变化，请重新定位")


def verified_pivots(first,second,ids,counts):
    """Two recorded stationary pivots, with an observed idle reset in between."""
    last=next(r for r in reversed(first) if r["row_type"]=="sample")
    old=[int(last["encoder_left"]),int(last["encoder_right"])]
    x,y,angle=initial_turn(first,ids[0],old)
    mark=next(i for i,r in enumerate(second) if r["event"]=="marker")
    start=next(r for r in second[mark:] if r["row_type"]=="sample")
    stationary_reset(second[:mark],old,[int(start["encoder_left"]),int(start["encoder_right"])])
    dx,dy,new_angle=initial_turn(second[mark:],ids[1],counts,continuation=True)
    pos=complex(x,y)+complex(dx,dy)*cmath.rect(1,math.radians(angle-90))
    angle+=new_angle-90
    if not (abs(pos)<=12 and 10<=angle<=80):
        raise ValueError("原地转向离开起点范围")
    return [pos.real,pos.imag,angle]


def edge_reference(first,second,outer,ids,counts):
    """Reconstruct the measured rest pose without treating the pause as progress."""
    if [(r["event"],r["reason"]) for r in outer if r["event"]] != [
            ("marker","1"),("orbit_stop","试验看护超时"),("drive_stop","base"),
            ("release","已释放控制"),("marker","2"),("recording_end","手动结束")]:
        raise ValueError("外弧停车原因不符")
    rows=[r for r in outer if r["row_type"]=="sample"]
    phases=list(dict.fromkeys(r["detour_phase"] for r in rows if r["detour_phase"]))
    if (phases!=["起点","向外避让","沿外弧绕过","停车等新帧"] or len(rows)<20
            or len({r["odom_epoch"] for r in rows})!=1
            or any(r["run_id"]!=ids[2] or r["base_online"]!="1" or r["arc_guard"] or
                   any(r[k]!="0" for k in ("near_bits","bump_drop_bits","overcurrent_bits","stop_unconfirmed",
                     "cliff_left","cliff_right","cliff_front_left","cliff_front_right","missed_samples","dropped_events"))
                   for r in rows)):
        raise ValueError("外弧记录不完整或存在障碍报警")
    start,end=rows[0],rows[-1]
    if (not end["last_zero_ack_s"] or any(float(start[k])!=0 for k in ("odom_x_mm","odom_y_mm","heading_deg"))
            or any([int(r["encoder_left"]),int(r["encoder_right"])]!=counts or
                any(r[k]!="0" for k in ("wheel_cmd_left_mm_s","wheel_cmd_right_mm_s",
                    "wheel_sent_left_mm_s","wheel_sent_right_mm_s","zero_pending")) for r in rows[-8:])):
        raise ValueError("外弧停车点已变")
    x,y,yaw=verified_pivots(first,second,ids,[int(start["encoder_left"]),int(start["encoder_right"])])
    p=complex(x,y)+complex(int(end["odom_x_mm"]),int(end["odom_y_mm"]))*cmath.rect(1,math.radians(yaw))
    return [p.real,p.imag,yaw+float(end["heading_deg"])]


def run(host, recording, counts, course, checkpoint=None, surveyed_reset=False, edge_gap=None):
    track_orbit = course in ("tight","edge")
    if course=="edge" and (checkpoint or surveyed_reset or edge_gap is not None):
        raise ValueError("贴边整程不可复用旧停车点或旧间隙")
    uri = "http://"+host+":8780"
    op = build_opener(ProxyHandler({}))
    def request(path, data=None):
        req = Request(uri+"/api/"+path, None if data is None else json.dumps(data).encode(),
                      {"Content-Type":"application/json","Origin":uri})
        try:
            with op.open(req, timeout=.45) as r:
                return json.load(r)
        except HTTPError as exc:
            raise RuntimeError(path, exc.code, json.load(exc).get("error")) from None
    def status():
        return request("state")
    def check(s,owner,braking=False,tracking=False):
        b,r = s["base"],s["recording"]
        v = s["vision"]
        if not (s["control"]==owner and not s["stop_pending"] and r["active"]
                and r["id"]==recording and not r["error"] and not r["dropped"]
                and v["mode"]==("follow" if tracking else "live") and v["live"]
                and not s["lift"]["direction"] and not any(s["lamp_head"]["enabled"])
                and (all(s["camera_head"]["enabled"]) if tracking else not any(s["camera_head"]["enabled"]))
                and (not tracking or (v["target"]=="person" and v["model_live"] and
                                      v["selection"]=="highest" and v["raw_age_ms"]<=850 and
                                      (v["frame_age_ms"]<=850 or
                                       (track_orbit and braking and v["frame_age_ms"]<1400))))
                and s["lamp_sync"]["mode"]=="off" and not s["clean_button"]["pending"]
                and b["online"] and b["age_ms"]<200 and not b["stop_unconfirmed"]
                and ((not b["guard"] and not b["zero_pending"]) or (braking and b["zero_pending"]))
                and not b["arc_guard"] and not b["bump"] and not b["near"]
                and not any(b["cliff"]) and not b["overcurrent"] and not b["charger"] and max(b["near_signals"])<155):
            raise RuntimeError("interlock",b.get("link_state"),b.get("guard"),b.get("arc_guard"),b.get("near_signals"),
                               v.get("mode"),v.get("frame_age_ms"),b.get("age_ms"),s["camera_head"]["enabled"])
        return b

    survey = [0,0,90] if course in ("short","tight","edge") else [44,-420,-85]
    if surveyed_reset and (not checkpoint or course!="tight"):
        raise ValueError("只可重新核对原地转向的停车点")
    if edge_gap is not None and (course!="tight" or not checkpoint or len(checkpoint)!=3):
        raise ValueError("沿盒边路线须提供三份起步及外弧记录")
    if checkpoint and course=="tight":
        if (len(checkpoint)>(3 if edge_gap is not None else 2) or len(set(checkpoint))!=len(checkpoint) or recording in checkpoint or
                any(not re.fullmatch(r"[0-9]{8}T[0-9]{6}Z-[0-9a-f]{8}",k) for k in checkpoint)):
            raise ValueError("只可核对同一起点的转向记录")
        folder = Path.home()/".local/state/lighting-console/experiments"
        path, = folder.glob(checkpoint[0]+"_*.csv")
        with path.open(encoding="utf-8-sig") as fp:
            earlier=list(csv.DictReader(fp))
        previous=counts
        if surveyed_reset:
            s=status()
            if s["recording"]["id"]!=recording or not s["recording"]["active"] or s["recording"]["marks"]:
                raise ValueError("唤醒记录不匹配")
            last_part=earlier
            if edge_gap is not None:
                final_path,=folder.glob(checkpoint[-1]+"_*.csv")
                with final_path.open(encoding="utf-8-sig") as fp:
                    last_part=list(csv.DictReader(fp))
            last=next(r for r in reversed(last_part) if r["row_type"]=="sample")
            previous=[int(last["encoder_left"]),int(last["encoder_right"])]
            live, = folder.glob(recording+"_*.csv.part")
            with live.open(encoding="utf-8-sig") as fp:
                wake_rows=list(csv.DictReader(fp))
            stationary_reset(wake_rows,previous,counts)
            if (wake_rows[-1]["odom_epoch"]!=str(s["base"]["odom_epoch"]) or
                    not 0<=time.monotonic()-float(wake_rows[-1]["monotonic_s"])<2):
                raise ValueError("静置记录过期")
        if len(checkpoint)==3:
            def read_part(rid):
                path,=folder.glob(rid+"_*.csv")
                with path.open(encoding="utf-8-sig") as fp:return list(csv.DictReader(fp))
            survey=edge_reference(earlier,read_part(checkpoint[1]),read_part(checkpoint[2]),checkpoint,previous)
            print("verified outer point",survey,flush=True)
        elif len(checkpoint)==2:
            if surveyed_reset:raise ValueError("请重新核对起点")
            path,=folder.glob(checkpoint[1]+"_*.csv")
            with path.open(encoding="utf-8-sig") as fp:
                survey=verified_pivots(earlier,list(csv.DictReader(fp)),checkpoint,counts)
        else:
            survey=initial_turn(earlier,checkpoint[0],previous)
        if edge_gap is None:print("verified initial turn",survey,flush=True)
    elif checkpoint:
        if course!="short" or recording in checkpoint or len(set(checkpoint))!=len(checkpoint) or len(checkpoint)>3:
            raise ValueError("续行须新建独立的短弧记录")
        survey = turn_checkpoint(checkpoint[-1],counts,checkpoint[:-1])
        print("verified rest pose",survey,flush=True)
    for _ in range(12):
        s=status()
        b=check(s,"free")
        if (s["base_mode"]!="manual" or b["direction"] or b["requested_wheels"]!=[0,0]
                or s["recording"]["marks"] or s["recording"]["samples"]<1
                or b["mode"]!=b["passive_mode"] or b["encoders"]!=counts):
            raise RuntimeError("start pose changed")
        time.sleep(.095)
    epoch=b["odom_epoch"]
    lease=request("lease",{})["lease"]
    seq=0
    def send(s,action,**args):
        nonlocal seq
        seq+=1
        request("command",dict(lease=lease,seq=seq,stamp=s["stamp"],action=action,recording=recording,**args))
    try:
        request("recordings/mark",dict(id=recording))
        s=status()
        check(s,"yours")
        if s["vision"]["target"]!="person" or s["vision"]["selection"]!="highest":
            raise RuntimeError("须先选择最高分人体")
        if track_orbit:
            pan,tilt = s["camera_head"]["parked"]
            if edge_gap is not None:
                if not (87<=pan<=90 and -20<=tilt<=0):
                    raise RuntimeError("请核对外弧停车时的相机方位")
            elif checkpoint:
                if not (0<=pan<=90 and abs(pan-(90-survey[2]))<=12 and -25<=tilt<=5):
                    raise RuntimeError("停车点相机朝向不符")
            elif [pan,tilt]!=[0.,-10.]:
                raise RuntimeError("请先重新核对正前方坐姿构图")
            # Hold the confirmed framing even when the first image error
            # is within the dead band and tracking requests no corrections.
            if checkpoint and edge_gap is None:
                pan, tilt=90-survey[2], -10.
            for axis,degrees in (("pan",pan),("tilt",tilt)):
                send(status(),"head",head="camera",axis=axis,degrees=degrees)
        send(status(),"vision",mode="follow",orbit=track_orbit)
        until = time.monotonic()+18
        while True:
            request("heartbeat",dict(lease=lease))
            time.sleep(.12)
            s=status()
            v=s["vision"]
            cam=s["camera_head"]
            if (v["model_live"] and v.get("selected_score") is not None and v["frame_age_ms"]<650
                    and (not track_orbit or (v.get("detector_size"),v.get("detector_height"))==(288,192))
                    and all(cam["enabled"]) and cam["offset"] and abs(cam["offset"][0])<125):
                print("person",v["people"],v["selected_score"],"pan/tilt",cam["position"],"px",cam["offset"],flush=True)
                break
            if time.monotonic()>until:
                raise RuntimeError("未找到居中人体，未启动车轮")
        b=check(s,"yours",tracking=True)
        if b["encoders"]!=counts or b["odom_epoch"]!=epoch:
            raise RuntimeError("等待人体时车位已变")
        send(s,"orbit_prepare",epoch=epoch,encoders=counts,survey=survey,course=course,checked=True,track_person=True,
             turn_only=bool(checkpoint and course=="tight" and edge_gap is None),
             outer_rest=edge_gap is not None,edge_gap_cm=edge_gap,
             checkpoint=counts if checkpoint else None,rejoined=bool(course=="short" and checkpoint and len(checkpoint)==3))
        trial=seq
        start=time.monotonic()
        last=0
        phase=None
        while True:
            s=status()
            d=s["arc"].get("detour") or {}
            b=s["base"]
            now=time.monotonic()
            if s["arc"].get("trial")!=trial or d.get("failure") or b.get("odom_epoch")!=epoch:
                raise RuntimeError("route expired",d.get("failure"),b.get("arc_guard"))
            if phase!=d["phase"] or now-last>3:
                last=now
                phase=d["phase"]
                print(round(now-start,2),phase,d["progress_cm"],"cm",s["arc"].get("estimated_m"),
                      "m",b["odom_mm"],b["heading_deg"],b["requested_wheels"],max(b["near_signals"]),
                      "rejoined",d["rejoined"],flush=True)
            check(s,"yours",braking=d.get("brake"),tracking=True)
            if d.get("finished") and d.get("rejoined"):
                time.sleep(.14)  # Keep the stationary confirmation visible for one recorder sample.
                break
            send(s,"orbit_tick",run=trial,encoders=counts)
            time.sleep(.054)
    finally:
        try:
            seq+=1
            request("command",dict(action="drive_stop",lease=lease,seq=seq))
        finally:
            request("release",dict(lease=lease))
            time.sleep(.52)
            s=status()
            for _ in range(8):
                time.sleep(.092)
                b=status()["base"]
                if not (b["online"] and b["odom_epoch"]==epoch and b["age_ms"]<200 and
                        b["encoders"]==s["base"].get("encoders") and b["requested_wheels"]==[0,0]
                        and b["sent_wheels"]==[0,0] and not b["zero_pending"] and not b["stop_unconfirmed"]):
                    raise RuntimeError("stop unverified")
            print("STOP",s["control"],b["encoders"],b["odom_mm"],b["heading_deg"],b["requested_wheels"],b["arc_guard"],flush=True)
            if s["control"]=="free":
                request("recordings/mark",dict(id=recording))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--host",choices=["192.168.0.5","192.168.50.1"],required=True)
    parser.add_argument("--recording",required=True)
    parser.add_argument("--encoders",type=int,nargs=2,required=True)
    parser.add_argument("--course",choices=["outside","short","tight","edge"],required=True)
    parser.add_argument("--turn-recording",action="append")
    parser.add_argument("--rechecked-stationary-reset",action="store_true")
    parser.add_argument("--measured-edge-gap-cm",type=float)
    parser.add_argument("--surveyed-start-and-clear-path",action="store_true",required=True)
    args=parser.parse_args()
    run(args.host,args.recording,args.encoders,args.course,args.turn_recording,args.rechecked_stationary_reset,args.measured_edge_gap_cm)
