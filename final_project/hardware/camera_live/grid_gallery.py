"""Build an offline photograph viewer from an analyzed camera grid."""

import csv
import json
from collections import defaultdict
from html import escape
from pathlib import Path


def pose_logs(root):
    return sorted([*root.glob("*/poses.jsonl"), *root.glob("*/single-poses.jsonl")])


def middle_frame(pose):
    return pose["frames"][len(pose["frames"])//2]


def finished_run(root):
    checks=[]
    for path in root.glob("*/end-state.json"):
        record=json.loads(path.read_text())
        if "outcome" in record:
            checks.append((record["readback_monotonic"],path.parent,record))
    if not checks:
        return ""
    _,directory,record=max(checks,key=lambda v:v[0])
    last=record["last"]
    disabled="两路舵机输出已关闭。" if record["servo_outputs_off"] else "输出关闭状态尚未确认。"
    if record["outcome"]=="completed":
        return f'<p>本轮完整扫描已结束，最后回到水平 {last["pan_deg"]}°、俯仰 {last["tilt_deg"]}°。{disabled}</p>'
    reason={"stopped_no_visible_travel":"首次未检出可见位移，已停机",
            "stopped_image_unconfirmed":"图像没能确认指令方向上的移动，已停机"}.get(record["outcome"],"扫描已中断")
    previous=record.get("reference")
    link=lambda pose,text: f'<a href="{escape(directory.name+"/"+pose["image"],quote=True)}">{text}</a>'
    origin=(f'从水平 {previous["pan_deg"]}°、俯仰 {previous["tilt_deg"]}°' if previous else "本步")
    before=link(previous,"上一步原图")+"　" if previous else ""
    return (f'<p>{reason}。{origin}到水平 {last["pan_deg"]}°、俯仰 {last["tilt_deg"]}°。'
            f'{disabled}　{before}{link(last,"停机原图")}</p>')


def build_gallery(root):
    summary = json.loads((root / "grid-summary.json").read_text())
    with (root / "grid-matches.csv").open(encoding="utf-8-sig", newline="") as f:
        matches = list(csv.DictReader(f))
    poses = {}
    exposures = {}
    by_run = defaultdict(list)
    for p in pose_logs(root):
        run = p.parent.name
        for line in p.read_text().splitlines():
            record = json.loads(line)
            poses[run, record["index"]] = record
            for frame in record["frames"]:
                exposures[run,frame["seq"]]=record,frame
        by_run[run] = [m for m in matches if m["run"] == run]
    cells = {}
    for cell in summary["sampled"]:
        pan, tilt = cell["pan_deg"], cell["tilt_deg"]
        run, filename = cell["file"].split("/")
        pose = poses[run, int(filename.split("_")[0])]
        def link(frame):
            return f'{run}/{frame["name"]}'
        item = {"pan": pan, "tilt": tilt, "images": [link(f) for f in pose["frames"]],
                "live_status":pose.get("live_check",{}).get("check") if len(pose["frames"])==1 else None,
                "seq": [f["seq"] for f in pose["frames"]]}
        if tilt:
            rows = [m for m in by_run[run] if m["comparison"]=="tilt_step"
                    and int(m["pan_to"])==pan and int(m["tilt_to"])==tilt]
        elif pan:
            near = pan-5 if pan>0 else pan+5
            rows = [m for m in by_run[run] if m["comparison"]=="pan_neighbors" and m["tilt_to"]=="0"
                    and {int(m["pan_to"]),int(m["pan_from"])}=={near,pan}]
        else:
            rows = [m for m in by_run[run] if m["comparison"]=="whole_run_return_residual"]
        if rows:
            match = rows[0]
            reverse = bool(pan<0 and not tilt)
            sides = ("to", "from") if reverse else ("from", "to")
            def describe(side):
                p = poses[run, int(match[side+"_index"])]
                f=middle_frame(p)
                return {"name": link(f), "pan": p["pan_deg"],
                        "tilt": p["tilt_deg"], "frame": f["seq"]}
            sign = -1 if reverse else 1
            item.update(pair=[describe(s) for s in sides],
                        dx=sign*float(match["dx_px"]) if match["dx_px"] else None,
                        dy=sign*float(match["dy_px"]) if match["dy_px"] else None,
                        pairs=match["agreeing_pairs"], status=match["classification"],
                        kind=match["comparison"])
        live=pose.get("live_check",{})
        reference=exposures.get((run,live.get("reference_frame")))
        if len(pose["frames"])==1 and reference is not None:
            pair=[]
            for point,frame in (reference,(pose,middle_frame(pose))):
                pair.append(dict(name=link(frame),pan=point["pan_deg"],tilt=point["tilt_deg"],frame=frame["seq"]))
            shift=live.get("shift_px",[None,None])
            item.update(pair=pair,dx=round(shift[0],1) if shift[0] is not None else None,
                        dy=round(shift[1],1) if shift[1] is not None else None,
                        inliers=live.get("inliers",0),status=live.get("check"),kind="live_step")
        if tilt:
            returns = [m for m in by_run[run] if m["comparison"]=="tilt_return_residual"
                       and int(m["pan_to"])==pan]
            if returns:
                item["returned"] = {"name": returns[0]["to_file"], "residual": returns[0]["net_px"]}
        cells[f"{pan},{tilt}"] = item
    target=summary.get("target",{})
    pans=target.get("pan_relative_deg",summary["pan_commands_deg"])
    tilts=target.get("tilt_down_deg",summary["tilt_commands_deg"])
    total=len(pans)*len(tilts)
    data = dict(pans=pans, tilts=tilts, cells=cells)
    frames=sum(s["frames"] for s in summary["runs"].values())
    page=PAGE.replace("{{COUNT}}",str(len(cells))).replace("{{FRAMES}}",str(frames))
    page=page.replace("{{RUN_RESULT}}",finished_run(root))
    page=page.replace("{{TOTAL}}",str(total)).replace("{{MISSING}}",str(total-len(cells)))
    archive_link=('<a href="prior-mount-tilt.csv">底座横放前的俯仰记录（单独一列，未计入当前实拍）</a>'
                  if (root/"prior-mount-tilt.csv").is_file() else "")
    page=page.replace("{{ARCHIVE}}",archive_link)
    plot_link=('<a href="tilt-five-by-pan.png">37 列低头 5° 的位移与回位</a>'
               if (root/"tilt-five-by-pan.png").is_file() else "")
    page=page.replace("{{PAN_PLOT}}",plot_link)
    travel_link=('<a href="tilt-travel-grid.png">各俯仰步进的位移图</a>　<a href="tilt-step-summary.csv">各俯仰步进统计</a>'
                 if (root/"tilt-travel-grid.png").is_file() else "")
    page=page.replace("{{TRAVEL_PLOT}}",travel_link)
    (root / "index.html").write_text(page.replace("{{DATA}}",json.dumps(data,ensure_ascii=False)), encoding="utf-8")


PAGE = """<!DOCTYPE html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Waveshare 云台实拍角度表</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f5f4ef;color:#202925;font-family:"Microsoft YaHei",system-ui,sans-serif}
main{max-width:1140px;margin:auto;padding:26px 22px 50px}h1{margin:0;font-size:clamp(23px,3vw,34px)}
p{margin:.5rem 0 1.15rem;line-height:1.65}h2{font-size:19px;margin:1.2rem 0 .4rem}
a{color:#09645c}figure{min-width:0;margin:0}figure img{display:block;width:100%;aspect-ratio:16/9;background:#16201e;border-radius:4px}
figcaption{margin:.35rem 0;font-size:14px}.pair{display:grid;grid-template-columns:1fr 1fr;gap:12px}
.angleblock{overflow-x:auto;margin:.8rem 0 1.2rem}table{border-collapse:separate;border-spacing:2px;table-layout:fixed;width:100%;min-width:1075px}
th,td{text-align:center;font-size:12px}th:first-child{width:65px;text-align:left;position:sticky;left:0;background:#f5f4ef;z-index:1}
td a,td span{display:block;padding:6px 0;text-decoration:none;border-radius:3px}
td a{background:#e2ede6;border:1px solid #bccdc5;color:#18554b}td a[aria-current=true]{background:#07594d;color:white;border-color:#07594d}
td span{background:#e6e5e0;color:#777}td a[data-review=true]{background:#ffe6b9;border-color:#c38a2e;color:#693e09}
td a:hover,td a:focus-visible{outline:2px solid #448a78;outline-offset:-2px}
#motion{font-weight:650}nav{display:flex;gap:16px;flex-wrap:wrap}noscript{display:block}
@media(max-width:650px){main{padding:16px 10px}.pair{grid-template-columns:1fr}.angleblock{margin:.5rem 0}}
</style><main>
<h1>Waveshare 云台实拍角度表</h1>
<p>每格 5°，共 {{TOTAL}} 格。已实拍 {{COUNT}} 格，留存 {{FRAMES}} 张原图，待测 {{MISSING}} 格。</p>
{{RUN_RESULT}}
<h2>水平 × 俯仰</h2>
<p>列是水平角（度），以镜头原先正对你为 0°。行是从回零位置向下的俯仰角。点有颜色的格子可以比较原图。橙色标记触发停机的格子，灰格尚未实拍。</p>
<div id="angles"></div>
<section aria-live="polite"><h2 id="selection">相邻画面对照</h2>
<div class="pair"><figure><a id="firstLink"><img id="first" alt="参考位置的原始相机画面"></a><figcaption id="firstText"></figcaption></figure>
<figure><a id="secondLink"><img id="second" alt="目标位置的原始相机画面"></a><figcaption id="secondText"></figcaption></figure></div>
<p id="motion"></p><nav id="frames" aria-label="此格原图"></nav></section>
<p>角度为舵机指令值。位移使用原图像素，向右和向下为正。</p>
<p>{{TRAVEL_PLOT}}　<a href="grid-columns.csv">各水平角的俯仰实测</a>　<a href="grid-coverage.csv">全部角度的采集状态</a>　<a href="grid-matches.csv">逐步位移 CSV</a>　<a href="grid-contact.jpg">照片总览</a>　{{PAN_PLOT}}　{{ARCHIVE}}</p>
<noscript>可以打开照片总览或逐步位移 CSV 查看结果。</noscript></main>
<script>
const data={{DATA}};
const $=id=>document.getElementById(id);
const sign=n=>(n>0?"+":"")+n;
function selectCell(key){
 const c=data.cells[key];
 document.querySelectorAll("[aria-current]").forEach(a=>a.removeAttribute("aria-current"));
 const current=$("cell_"+key);if(current)current.setAttribute("aria-current","true");
 $("selection").textContent="水平 "+sign(c.pan)+"°，俯仰 "+c.tilt+"°";
 const mid=Math.floor(c.images.length/2);
 const self={name:c.images[mid],pan:c.pan,tilt:c.tilt,frame:c.seq[mid]};
 const pair=c.pair||[self,self];
 pair.forEach((p,i)=>{
  const id=i?"second":"first";
  $(id).src=p.name;$(id+"Link").href=p.name;
  $(id+"Text").textContent=(i?"测量图":"参照图")+"　水平 "+sign(p.pan)+"°　俯仰 "+p.tilt+"°　帧 "+p.frame;
 });
 const label=c.kind==="whole_run_return_residual"?"水平全程回中偏差":"固定背景位移";
 const note=c.kind==="live_step"?"实时单张匹配，"+c.inliers+" 个特征吻合。":c.pairs+" 组帧对吻合。";
 const status={no_visible_travel:"未检出可见位移，已停机。",inconsistent_direction:"图像位移方向异常，已停机。",insufficient_features:"可用特征不足，已停机。",moved_while_held:"保持原角度期间画面发生位移，已停机。"};
 $("motion").textContent=(status[c.live_status]||"")+(c.dx!=null?label+"　水平 "+sign(c.dx)+" px，垂直 "+sign(c.dy)+" px。"+note:"图像匹配未能确定本格位移。");
 $("frames").replaceChildren(...c.images.map((url,i)=>{
  const a=document.createElement("a");a.href=url;a.textContent="本格原图 "+(i+1)+"（帧 "+c.seq[i]+"）";return a;
 }));
 if(c.returned){const a=document.createElement("a");a.href=c.returned.name;
  a.textContent="回零后的原图"+(c.returned.residual?"（偏差 "+c.returned.residual+" px）":"");$("frames").append(a);}
}
{
 const cols=data.pans, div=document.createElement("div");div.className="angleblock";div.tabIndex=0;div.setAttribute("aria-label","二维角度表，可左右滚动");
 const table=document.createElement("table"), head=table.createTHead().insertRow();
 for(const name of ["水平角 °",...cols.map(sign)]){const th=document.createElement("th");th.textContent=name;head.append(th);}
 const body=table.createTBody();
 for(const tilt of data.tilts){
  const row=body.insertRow(), label=document.createElement("th");label.scope="row";label.textContent="低头 "+tilt+"°";row.append(label);
  for(const pan of cols){
   const key=pan+","+tilt,td=row.insertCell(), cell=data.cells[key];
   const e=document.createElement(cell?"a":"span");
   if(cell){e.href=cell.images[Math.floor(cell.images.length/2)];e.id="cell_"+key;e.textContent="●";e.title="水平 "+pan+"°，低头 "+tilt+"°，查看原图";e.setAttribute("aria-label",e.title);
    if(cell.live_status&&!["moving","stationary"].includes(cell.live_status)){e.dataset.review="true";e.textContent="!";}
    e.onclick=event=>{event.preventDefault();selectCell(key);};}
   else{e.textContent="—";e.title="此位置尚无实拍";}td.append(e);
  }
 }
 div.append(table);$("angles").append(div);
}
const captured=Object.values(data.cells);
const stopCell=captured.find(c=>c.live_status&&!["moving","stationary"].includes(c.live_status));
const deepest=captured.reduce((a,b)=>(b.tilt>a.tilt||(b.tilt===a.tilt&&Math.abs(b.pan)<Math.abs(a.pan)))?b:a);
const initial=stopCell||deepest;
selectCell(initial.pan+","+initial.tilt);
</script></html>"""


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    build_gallery(parser.parse_args().root)
