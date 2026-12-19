from pathlib import Path
import csv,math,statistics,json
folder=Path(__file__).resolve().parent
def read(name):
 with (folder/name).open(encoding="utf-8-sig") as f:return list(csv.DictReader(f))
def write(name,items):
 with (folder/name).open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=items[0].keys());w.writeheader();w.writerows(items)
raw=read("obstacle.csv")
s=[r for r in raw if r["row_type"]=='sample' and r["base_link_state"]=='online']
marks={int(x['reason']):float(x["trial_s"]) for x in raw if x["event"]=="marker"}
def batch(v,a,b):return [x for x in v if a<=float(x["trial_s"])<=b]
ir="near_left near_left_front near_left_center near_right_center near_right_front near_right".split()
def vals(r):return [int(r[k]) for k in ir]
def stats(k,x):
 return dict(phase=k,n=len(x),**{i:round(statistics.median(int(v[i]) for v in x),1) for i in ir},near_frames=sum(1 for v in x if int(v["near_bits"])),bump_drop_frames=sum(1 for v in x if int(v["bump_drop_bits"])))
ref=read("long_arc.csv")
s0=[r for r in ref if r['row_type']=='sample']
before=stats('previous',batch(s0,1,7))
atbox=stats('with_box',batch(s,174,180))
after=stats('after_approach',batch(s,186,192))
summary=[before,atbox,after]
write('obstacle_ir.csv',summary)
z0=complex(58,-160)
z1=complex(574,-604)
u=(z1-z0)/abs(z1-z0)
def point(r):
 return (complex(float(r["odom_x_mm"]),float(r["odom_y_mm"]))-z0)/u/10
def pxy(p):return [round(p.real,2),round(p.imag,2)]
line=[pxy(point(r)) for r in batch(s0,8.0,21)]
test=batch(s,marks[5],marks[6])
app=[pxy(point(r)) for r in test]
def wheel(a,b,k):return ((int(b['encoder_'+k])-int(a['encoder_'+k])+32768)%65536-32768)*math.pi*72/508.8
def net(rs):return (wheel(rs[0],rs[-1],"left")+wheel(rs[0],rs[-1],"right"))/20
print("approach cm",net(test),app[0],app[-1],summary)

runs = read('detour_simulation.csv')
trace = read('detour_trace.csv')
assert len(runs)==4 and all(r["rejoined"]==r["stopped"]=="1" for r in runs)
assert not any(int(r["near_bits"]) or int(r["bump_drop_bits"]) for r in s)
assert len({(r["encoder_left"],r["encoder_right"]) for r in s if float(r["trial_s"])>=marks[6]})==1
assert all(a["n"]==60 for a in summary)
def mode(row): return ("逆时针" if row["direction"]=="ccw" else "顺时针")+" · "+row["side"]
series={}
for row in runs:
 key=row["run"]
 steps=[v for v in trace if v["run"]==key]
 # Group in 1-second intervals and keep the last OI command sample.
 series[key]=[[round(float(r["t"]),1),round(100*float(r["s"]),1),round(100*float(r["radius"]),2),r["phase"]] for r in steps[:-1:10]+steps[-1:]]
options="".join(f'<option value="{r["run"]}">{mode(r)}</option>' for r in runs)
trows="".join(f'<tr><td>{mode(r)}</td><td>{r["travel_cm"]}</td><td>{r["rejoin_cm"]}</td><td>{r["final_progress_cm"]}</td><td>{r["goal_error_cm"]}</td></tr>' for r in runs)
rows="".join(f'<tr><td>{title}</td><td>{row["near_left_front"]:.0f}</td><td>{row["near_left_center"]:.0f}</td><td>{row["near_right_center"]:.0f}</td><td>{row["near_frames"]} / {row["n"]}</td></tr>' for title,row in zip(["原路线参考","盒子放好后","接近后停车"],summary))
page="""<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>绕过外卖盒后，能回到原终点吗？</title>
<style>
*{box-sizing:border-box}body{margin:0 auto;max-width:960px;padding:32px 18px 68px;font:16px/1.7 system-ui,"Microsoft YaHei",sans-serif;background:#f4f6f2;color:#153933}
h1,h2{line-height:1.35;letter-spacing:-.03em;margin:.4em 0}h1{font-size:clamp(26px,4vw,38px)}h2{font-size:23px}
header{margin:12px 0 22px}article{padding:clamp(16px,4vw,32px);background:white;border:1px solid #d9e3de;border-radius:17px;margin:18px 0}
p{margin:.8em 0}small,nav,.hint{font-size:.89rem;color:#536965}strong,a{color:#00654f}a{display:inline-block;margin-right:14px}b{color:#975020}
.k{display:inline-block;font-size:.85rem;font-weight:700;letter-spacing:.06em;color:#98522b;background:#fdf0df;border-radius:7px;padding:4px 10px}
.k.ok{background:#e5f6ee;color:#166a50}.dim{overflow:auto}table{border-collapse:collapse;width:100%;white-space:nowrap;font-size:14px;font-variant-numeric:tabular-nums}
th,td{padding:10px;border-bottom:1px solid #dfebe4;text-align:right}th:first-child,td:first-child{text-align:left}th{background:#f1f6f4}
svg{display:block;width:100%;font-family:inherit}svg text{fill:#254740}#map{max-height:420px}label.row{display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:10px}
select{font:inherit;padding:.3em .65em;background:#fff;border:1px solid #89af9d;border-radius:8px;color:inherit}
input{width:100%;accent-color:#11674e}output{font-variant-numeric:tabular-nums;font-size:.93rem}#detail{background:#eef6f2;border-radius:10px;padding:14px;margin:10px 0}
@media(max-width:580px){body{padding:16px 10px;font-size:15px}td,th{padding:8px}.dim{margin:0 -7px}}
</style>
<header><small>移动照明机器人　/　圆弧实验　/　半径 2.50 m</small>
<h1>绕过外卖盒后，能回到原终点吗？</h1>
<p>在当前短弧上，规划器拒绝发车。另用更长的路线验证了自动绕行、并回和终点停车。两组结论分别来自实车记录与电脑模拟。</p>
<nav><a href="long_arc.html">原弧往返</a><a href="report.html">三个半径对照</a><a href="obstacle.csv">实车原始记录</a><a href="detour_simulation.csv">模拟汇总</a></nav></header>
<article><span class="k">01　实车 · 接近后停车</span>
<h2>沿原方向试走 @DIST cm，红外没有报障</h2>
<p>试验程序在约 4 cm 处主动停车。记录中 @N 个在线采样点都没有近障位或碰撞、落轮位。停止后至记录结束，两轮编码器保持不变。没有执行实车绕行。</p>
<div class="dim"><table><thead><tr><th>静止片段</th><th>左前</th><th>左中</th><th>右中</th><th>近障帧</th></tr></thead><tbody>@ROWS</tbody></table></div>
<p class="hint">每段 6 秒、60 个记录点，表中为信号强度中位数。左中信号增强，但无法直接换算成厘米。原弧参考来自上一轮，视角和位置有差异。</p>
<h2>原终点距盒子远端只剩约 16 cm</h2>
<svg viewBox="0 0 600 159" role="img" aria-label="沿原弧展开，盒子约占第 32 至 52 厘米，终点在第 68.33 厘米">
<path d="M45 86 H564" stroke="#87a29b" stroke-width="3"/>
<rect x="237" y="54" width="120" height="54" rx="6" fill="#f5b87d"/>
<rect x="347" y="48" width="216" height="68" rx="30" fill="#926133" opacity=".09"/>
<rect x="347" y="48" width="216" height="68" rx="30" fill="none" stroke="#ae6a32" stroke-dasharray="5 4"/>
<path d="M357 68 H455 M357 63 v10 M455 63 v10" stroke="#754420" stroke-width="2"/>
<path d="M45 74 v24 M455 28 v96" stroke="#146850" stroke-width="3"/>
<g font-size="17" text-anchor="middle"><text x="45" y="132">起点 0</text><text x="297" y="86">外卖盒</text><text x="237" y="132">32</text><text x="357" y="132">52</text><text x="455" y="21">终点 68.33 cm</text><text x="406" y="93">16.33</text><text x="464" y="146">虚线为车身范围</text></g></svg>
<p>将原弧展开，以保险杠前约 15 cm 加上估算的 17 cm 轮轴到车身前缘间距，盒子沿弧占约 20 cm。若它占据原弧中心线，末端余量小于模型采用的 18 cm 车身半径，且还需转向和并回。<b>盒后到墙约 60 cm 并不会延长原弧。</b></p>
<p class="hint">图为估算，未实测盒子的横向边界。两次试验的起点按同一里程坐标相差约 @GAP cm，不能据此断言一定会碰撞。出于保守考虑，程序拒绝这组输入，未改动目标位置。</p>
<a href="obstacle_ir.csv">六路红外对照</a><a href="long_segments.csv">原弧里程</a></article>
<article><span class="k ok">02　电脑模拟 · 有足够空间的对照</span>
<h2>绕行会改变轮程，终点按原弧进度确定</h2>
<p>保持 2.50 m 半径，将原弧设为 520 cm。假设障碍位于 240–260 cm，向原弧两侧各占 10 cm。外绕组提供外侧 105 cm、内侧 85 cm 净空。内绕组把外侧标成未知，规划器只考虑内侧。</p>
<label class="row">切换轨迹<select id="which">@OPTIONS</select></label>
<svg viewBox="0 -10 630 361" id="map" role="img" aria-label="虚线为原弧，绿色为模拟轨迹，橙色为障碍，深色圆盘为车身">
<path id="guide" fill="none" stroke="#94a8a2" stroke-width="3" stroke-dasharray="7 6"/>
<polygon id="box" fill="#e1964c"/><polyline id="run" fill="none" stroke="#147d62" stroke-width="4" stroke-linecap="round"/>
<path id="ray" stroke="#8ba7a1" stroke-width="1.6" stroke-dasharray="3 4"/>
<g font-size="16" text-anchor="middle"><path d="M325 53 L394 12 H420" fill="none" stroke="#bf7439"/><text x="442" y="18">障碍</text><text id="start" y="244">起点</text><text id="end" y="244">原终点</text>
<circle id="goal" r="7" fill="white" stroke="#147d62" stroke-width="4"/><circle id="car" r="18" fill="#163d37" fill-opacity=".85" stroke="#fff" stroke-width="1.5"/>
<circle cx="315" cy="307" r="7" fill="#147d62"/><text x="315" y="338">固定圆心 · 人</text></g></svg>
<p class="hint">灰虚线为原弧，绿色为模拟轮轴轨迹，橙色为障碍。深色圆盘按 18 cm 车身半径绘制。拖动滑块查看各阶段。</p>
<div id="detail"><input type="range" id="time" min="0" value="0" aria-label="模拟时间"><output id="step"></output></div>
<div class="dim"><table><thead><tr><th>模拟方向</th><th>轮轴路程</th><th>计划并回处</th><th>最终原弧进度</th><th>距目标点</th></tr></thead><tbody>@TROWS</tbody></table></div>
<p class="hint">单位 cm。控制器接收投影人体框和虚拟编码器里程，步长 0.1 秒，图中约每秒取一点。模拟在原终点前 1.2 cm 内请求停车，轮速即刻归零，无打滑、通信抖动或制动滑行。误差不代表真车精度。未模拟红外发现未知障碍。</p>
<a href="detour_trace.csv">模拟逐步记录</a><a href="analyze_obstacle.py">实车统计与制图</a><a href="simulate_detour.py">复现实验</a>
</article>
<script>
const all=@SERIES, el=id=>document.getElementById(id), wheel=el("time"), choose=el("which");
let rows,dir;
function xy(s,r){const a=(s-260)/250;return [315+dir*r*Math.sin(a),307-r*Math.cos(a)]}
function set(id,attrs){for(const [k,v] of Object.entries(attrs))el(id).setAttribute(k,v)}
function move(){
 const [t,s,r,phase]=rows[+wheel.value], [x,y]=xy(s,r);
 set("car",{cx:x,cy:y});set("ray",{x1:315,y1:307,x2:x,y2:y});
 el("step").textContent=phase+"　·　"+t+" 秒　·　原弧进度 "+s+" / 520 cm　·　实际模拟半径 "+r+" cm";
}
function plot(){
 rows=all[choose.value];dir=choose.value.startsWith("ccw")?-1:1;
 set("guide",{d:"M"+Array.from({length:105},(_,i)=>xy(5*i,250)).join(" L")});
 set("run",{points:rows.map(r=>xy(r[1],r[2])).join(" ")});
 set("box",{points:[[240,240],[260,240],[260,260],[240,260]].map(r=>xy(...r)).join(" ")});
 set("start",{x:xy(0,250)[0]});set("end",{x:xy(520,250)[0]});
 const [cx,cy]=xy(520,250);set("goal",{cx,cy});
 wheel.max=rows.length-1;wheel.value=rows.findIndex(r=>r[1]>=250);move();
}
choose.onchange=plot;wheel.oninput=move;plot();
</script></html>"""
for key,value in {"DIST":f"{net(test):.2f}", "N":len(s), "ROWS":rows, "GAP":f"{math.hypot(*app[0]):.1f}",
                  "OPTIONS":options,"TROWS":trows,"SERIES":json.dumps(series,ensure_ascii=False,separators=(",",":"))}.items():
 page=page.replace("@"+key,str(value))
(folder/"obstacle.html").write_text(page,encoding="utf-8")
