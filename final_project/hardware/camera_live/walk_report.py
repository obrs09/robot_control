"""Export a walking trial's measured positions, controller decisions and Pi health."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


def csv_export(rows, path, width, height):
    with path.open("w", newline="", encoding="utf-8-sig") as file:
        writer = csv.writer(file)
        writer.writerow(["试验时间_s", "相机帧号", "检测帧号", "候选人数", "置信度",
                         "目标X_px", "目标Y_px", "水平误差_px", "垂直误差_px",
                         "框左_px", "框上_px", "框右_px", "框下_px", "控制状态",
                         "水平指令_deg", "俯仰指令_deg", "水平修正被限幅", "俯仰修正被限幅",
                         "模型推理_ms", "采集到控制决策_ms", "处理器温度_C", "CPU频率_MHz", "固件标志",
                         "水平相对中位指令_deg","水平允许修正","俯仰允许修正","俯仰PWM已关闭",
                         "估计目标方位_deg","估计目标方位变化率_deg_s"])
        labels = {"waiting":"等待单人目标或新帧","low_score_or_cropped":"低分或画面截断",
                  "acquiring":"确认目标","centered":"中心容差内","follow":"发出角度修正","limit":"行程边界",
                  "axis_hold":"可用轴无需修正，另一轴保持"}
        for row in rows:
            err = row.get("error_px")
            point = [round(width/2+err[0],1), round(height/2+err[1],1)] if err is not None else ["",""]
            box = row["people"][0]["box"] if row["candidates"] == 1 else [""]*4
            flags = row.get("throttle_flags")
            enabled = row.get("axis_enabled",[True,True])
            commanded = [angle if on else "" for angle,on in zip(row["after"],enabled)]
            writer.writerow([row["t"], row["seq"], row["detector_frame"], row["candidates"], row.get("score",""),
                             *point, *(err or ["",""]), *box, labels[row["state"]], *commanded,
                             *[int(limited) for limited in row.get("limited",[False,False])],
                             row["inference_ms"], row["decision_age_ms"], row.get("temp_c",""),
                             row.get("cpu_mhz",""), hex(flags) if flags is not None else "",
                             row.get("pan_relative_deg",""), *row.get("usable_axes",["",""]),
                             row.get("tilt_pwm_off",""),row.get("target_bearing_deg",""),
                             row.get("estimated_bearing_rate_deg_s","")])


def summary(rows, width, height):
    acquired = [r for r in rows if "error_px" in r]
    errors = np.abs(np.array([r["error_px"] for r in acquired],float)).reshape(-1,2)
    bound = np.array([width*.025,height*.033])
    pos = [r.get("pan_relative_deg",r["after"][0]) for r in rows]
    samples = [r for r in rows if "temp_c" in r]
    dt = rows[-1]["capture"]-rows[0]["capture"]
    def median(values):
        return round(float(np.median(values)),2) if len(values) else None
    below = errors<=bound
    return dict(duration_between_camera_stamps_s=round(dt,2), rows=len(rows),
                detected_frames=sum(r["candidates"]>0 for r in rows),single_target_frames=len(acquired),
                single_target_score_median=median([r["score"] for r in acquired]),
                median_abs_x_px=median(errors[:,0]),median_abs_y_px=median(errors[:,1]),
                within_horizontal=int(below[:,0].sum()),within_both=int(below.all(axis=1).sum()),
                camera_fps=round((rows[-1]["seq"]-rows[0]["seq"])/dt,2),
                detector_fps=round((rows[-1]["detector_frame"]-rows[0]["detector_frame"])/dt,2),
                inference_median_ms=median([r["inference_ms"] for r in rows]),
                decision_age_median_ms=median([r["decision_age_ms"] for r in rows]),
                decision_age_p90_ms=round(float(np.percentile([r["decision_age_ms"] for r in rows],90)),1),
                pan_command_range_deg=[min(pos),max(pos)],pan_zero_deg=rows[0].get("pan_zero_deg",0),
                follow_commands=sum(r["state"]=="follow" for r in rows),
                pan_limited_frames=sum(bool(r.get("limited",[False,False])[0]) for r in rows),
                health_samples=len(samples),temp_c_range=[min(r["temp_c"] for r in samples),max(r["temp_c"] for r in samples)],
                soft_temp_flag_samples=sum(bool(r["throttle_flags"]&8) for r in samples),
                undervoltage_samples=sum(bool(r["throttle_flags"]&1) for r in samples),
                tilt_off_readbacks=sum(r.get("tilt_pwm_off") is True for r in samples))


def plot(rows, path):
    for root in (Path("/mnt/c/Windows/Fonts"), Path("C:/Windows/Fonts")):
        font = root/"msyh.ttc"
        if font.exists():
            font_manager.fontManager.addfont(str(font))
            plt.rcParams["font.family"] = font_manager.FontProperties(fname=str(font)).get_name()
            break
    plt.rcParams.update({"axes.unicode_minus":False, "font.size":10, "axes.spines.top":False,
                         "axes.spines.right":False, "axes.edgecolor":"#adb5bb","axes.labelcolor":"#273c4b",
                         "xtick.color":"#395161","ytick.color":"#395161","savefig.facecolor":"white"})
    t = np.array([r["t"] for r in rows])
    missing = np.array([r["candidates"] == 0 for r in rows])
    errors = np.array([r.get("error_px",[np.nan,np.nan]) for r in rows])
    angles = np.array([r["after"] for r in rows], dtype=float)
    signed = bool(rows[0].get("pan_zero_deg"))
    if signed:
        angles[:,0] = [r["pan_relative_deg"] for r in rows]
    tilt_enabled = any(r.get("axis_enabled",[True,True])[1] for r in rows)
    pan_clipped = np.array([r.get("limited",[False,False])[0] for r in rows])
    teal, blue, amber, purple = "#00796d","#3163aa","#b95a16","#8f4673"
    fig, axes = plt.subplots(4,1,figsize=(10.7,8.6),sharex=True,gridspec_kw={"height_ratios":[1.35,1,1,.85]})
    fig.subplots_adjust(left=.102,right=.976,top=.89,bottom=.076,hspace=.46)
    fig.text(.102,.967,"走动时的人体跟踪",fontsize=21,weight="bold",color="#152e41")
    fig.text(.102,.928,f"IMX708 广角相机  ·  YOLOX-Nano  ·  {len(rows)} 次检测  ·  灰色区间为模型未检出人",color="#4e606a")
    for ax in axes:
        ax.grid(axis="y",color="#dbe1e4",linewidth=.65)
        ax.set_axisbelow(True)
        ax.set_xlim(0,np.ceil(t[-1]))
        for i in np.flatnonzero(missing & ~np.r_[False,missing[:-1]]):
            j = i+1
            while j<len(t) and missing[j]:
                j += 1
            ax.axvspan(t[i], t[j] if j<len(t) else t[-1], color="#666f79",alpha=.12,lw=0)
    ax = axes[0]
    ax.axhline(0,color="#77858f",lw=.8)
    ax.plot(t,errors[:,0],color=blue,lw=1.8,label="水平误差")
    ax.plot(t,errors[:,1],color=teal,lw=1.4,label="垂直误差")
    ax.set_ylabel("像素")
    ax.set_title("人物跟踪点相对画面中心的位置",loc="left",fontsize=12,weight="bold")
    ax.legend(loc="lower right",ncol=2,frameon=False)
    ax = axes[1]
    ax.step(t,angles[:,0],where="post",color=blue,lw=1.6,label="水平（相对中位）" if signed else "水平")
    if tilt_enabled:
        ax.step(t,angles[:,1],where="post",color=teal,lw=1.5,label="俯仰")
    if pan_clipped.any():
        ax.scatter(t[pan_clipped],angles[pan_clipped,0],s=9,c=amber,label="水平修正被限幅",zorder=3)
    ax.margins(y=.14)
    ax.set_ylabel("指令角度 (°)")
    ax.set_title("两轴舵机指令" if tilt_enabled else "水平舵机指令（俯仰已断开）",loc="left",fontsize=12,weight="bold")
    ax.legend(loc="lower right",ncol=3,frameon=False)
    ax = axes[2]
    ax.plot(t,[r["inference_ms"] for r in rows],color=teal,lw=1.25,label="模型推理")
    ax.plot(t,[r["decision_age_ms"] for r in rows],color=purple,lw=1.45,label="采集到控制决策")
    ax.set_ylabel("毫秒")
    ax.set_title("每帧耗时",loc="left",fontsize=12,weight="bold")
    ax.legend(loc="upper right",ncol=2,frameon=False)
    health=[r for r in rows if "temp_c" in r]
    active=[r for r in health if r["throttle_flags"] & 8]
    ax = axes[3]
    ax.plot([r["t"] for r in health],[r["temp_c"] for r in health],color=amber,lw=1.6)
    if active:
        ax.scatter([r["t"] for r in active],[r["temp_c"] for r in active],color="#902e31",s=20,
                   label="软温度限制生效",zorder=3)
        ax.legend(loc="lower right",frameon=False)
    ax.set_ylim(min(r["temp_c"] for r in health)-.8,max(r["temp_c"] for r in health)+.5)
    ax.set_ylabel("温度 (°C)")
    ax.set_xlabel("测试时间 (秒)")
    ax.set_title("树莓派处理器温度",loc="left",fontsize=12,weight="bold")
    fig.savefig(path,dpi=140)
    plt.close(fig)


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("log",type=Path)
    parser.add_argument("--width",type=int,default=1152)
    parser.add_argument("--height",type=int,default=648)
    parser.add_argument("--prefix",default="walking")
    args=parser.parse_args()
    rows=[json.loads(line) for line in args.log.read_text().splitlines()]
    csv_export(rows,args.log.with_name(args.prefix+"-data.csv"),args.width,args.height)
    plot(rows,args.log.with_name(args.prefix+"-tracking.png"))
    args.log.with_name(args.prefix+"-summary.json").write_text(json.dumps(summary(rows,args.width,args.height),indent=2))
