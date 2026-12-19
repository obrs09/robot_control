"""Compare passive app recordings and read-only per-thread Linux IO counters."""
import csv,json,itertools,statistics
from collections import Counter
from pathlib import Path
here=Path(__file__).resolve().parent
def read(path):
    with path.open(encoding="utf-8-sig",newline="") as f:
        return list(csv.DictReader(f))
def analyze(path):
    raw=read(path)
    cut=[float(r["elapsed_s"]) for r in raw if r["event"]=="marker"]
    rows=[r for r in raw if r["row_type"]=="sample"]
    t=lambda r:float(r["elapsed_s"])
    stats={"n":len(rows),"start":rows[0]["utc"],"end":rows[-1]["utc"],"markers":cut,
        "mono_start":float(rows[0]["monotonic_s"])-t(rows[0]),
        "previous_good":float(rows[0]["base_sample_s"])-float(rows[0]["last_valid_ms"])/1000,
        "phases":[],"windows":[]}
    def changes(a,k):
        return [t(y) for x,y in zip(a,a[1:]) if x[k]!=y[k]]
    counts="stream_losses stream_retries serial_reopens base_reset_count base_discarded_bytes missed_samples dropped_events".split()
    stats["counters"]={k:[int(rows[0][k]),int(rows[-1][k])] for k in counts}
    checks="control_held stop_pending base_mode vision_mode lift_direction camera_pan_enabled camera_tilt_enabled lamp_pan_enabled lamp_tilt_enabled base_wake_sent_s wheel_sent_left_mm_s wheel_sent_right_mm_s wheel_target_left_mm_s wheel_target_right_mm_s base_last_reset_s".split()
    stats["states"]={k:sorted(set(r[k] for r in rows)) for k in checks}
    for i,a in itertools.groupby(rows,lambda r:sum(t(r)>=v for v in cut)):
        a=list(a)
        d=dict(n=len(a),span=[t(a[0]),t(a[-1])],link=dict(Counter(r["base_link_state"] for r in a)))
        d.update({k:int(a[-1][k])-int(a[0][k]) for k in counts})
        for k in ["stream_retries","serial_reopens"]:
            times=changes(a,k)
            if len(times)>1:d[k+"_median_s"]=round(statistics.median(y-x for x,y in zip(times,times[1:])),3)
        stats["phases"].append(d)
    for valid,group in itertools.groupby(rows,lambda r:r["base_link_state"] in ("online","confirming")):
        if not valid: continue
        a=list(group)
        samples=[r for r in a if r["base_online"]=="1"]
        stamps=[float(r["odom_stamp_s"]) for r in a if r["odom_stamp_s"]]
        w=dict(span=[t(a[0]),t(a[-1])],online_samples=len(samples),distinct_stamps=len(set(stamps)),
            first_sampled_packet=float(a[0]["base_sample_s"])-float(a[0]["last_valid_ms"])/1000,
            last_packet=max(stamps) if stamps else None,
            cliffs=sorted(set("".join(r["cliff_"+k] for k in ("left","front_left","front_right","right")) for r in samples)),
            encoders=sorted(set((r["encoder_left"],r["encoder_right"]) for r in samples)),
            **{k:int(a[0][k]) for k in counts[:4]})
        for k in ["stream_retries","serial_reopens"]:
            ts=[v for v in changes(rows,k) if v<=t(a[0])]
            if ts:w[k+"_ago_s"]=round(t(a[0])-ts[-1],3)
        stats["windows"].append(w)
    end=[w["last_packet"] for w in stats["windows"] if w["last_packet"]]
    stats["end_gaps_s"]=[round(y-x,6) for x,y in zip(end,end[1:])]
    return stats
report={"old":analyze(here.parent/"idle_acceptance_20261209/T01_IDLE_PASSIVE.csv"),"new":analyze(here/"T01_LINK_ABA.csv")}
io=read(here/"uart_worker_io.csv")
if io:
    report["worker"]={"span_s":[round(float(r["monotonic_s"])-report["new"]["mono_start"],2) for r in [io[0],io[-1]]],
                      "sums":{k:sum(int(r[k]) for r in io) for k in io[0] if k!="monotonic_s"}}
(here/"link_result.json").write_text(json.dumps(report,indent=2),encoding="utf8")
for name,s in report.items():
    print(name,{k:v for k,v in s.items() if k!="states"})
    if name=="new":print(s["states"])
