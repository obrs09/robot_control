"""Compare independent /proc thread byte-counter bursts with the last valid OI timestamps."""
import json,csv
from pathlib import Path
here=Path(__file__).resolve().parent
report=json.loads((here/"link_result.json").read_text())
last=report["new"]["windows"][-1]["last_packet"]
predicted=last+report["new"]["end_gaps_s"][0]
result={}
for name in ("uart_worker_io","uart_prediction"):
    with (here/(name+".csv")).open(encoding="utf-8-sig") as f: rows=list(csv.DictReader(f))
    start=float(rows[0]["monotonic_s"])
    end=float(rows[-1]["monotonic_s"])
    bursts=[]
    writes=[]
    prev_write=None
    for row in rows:
        t=float(row["monotonic_s"])
        rx,tx=int(row["rx_bytes"]),int(row["tx_bytes"])
        if tx:
            prev_write=t
            writes.append((t,tx))
        if not rx:continue
        if not bursts or t-bursts[-1]["end"]>1.0:
            bursts.append(dict(start=t,end=t,rx=0,calls=0,
                               previous_write_gap_s=round(t-prev_write,3) if prev_write else None))
        b=bursts[-1]
        b["rx"]+=rx
        b["calls"]+=int(row["read_calls"])
        b["end"]=t
    prior=last if name=="uart_prediction" else None
    for b in bursts:
        b["duration_s"]=round(b["end"]-b["start"],3)
        if prior:b["since_previous_end_s"]=round(b["end"]-prior,3)
        prior=b["end"]
    result[name]=dict(start=start,end=end,span=round(end-start,3),tx=sum(n for _,n in writes),
                      rx=sum(b["rx"] for b in bursts),bursts=bursts)
    if name=="uart_prediction":
        result[name].update(reference=last,predicted_end=predicted,
            nearest_end_error_s=round(min((b["end"]-predicted for b in bursts),key=abs),3) if bursts else None)
    print(name,result[name])
(here/"worker_result.json").write_text(json.dumps(result,indent=2),encoding="utf8")
