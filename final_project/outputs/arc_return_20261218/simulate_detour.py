"""Run from the complete project using the same isolated test dependencies as the console."""
import csv
import math
import sys
from pathlib import Path

folder = Path(__file__).resolve().parent
sys.path.insert(0, str(folder.parents[1] / "hardware/console"))
from test_arc_detour import ROUTE, simulate
from arc_detour import plan_detour

try:
    plan_detour(2.5, ROUTE | dict(length_cm=68.33,near_cm=32))
except ValueError as exc:
    print("Short course rejected:", exc)
else:
    raise AssertionError("Short course accepted")

runs = []
samples = []
for direction in ("ccw","cw"):
    for outer in (105,0):
        spec = ROUTE | dict(direction=direction, outer_clear_cm=outer)
        arc, trace = simulate(spec)
        p = arc.detour.plan
        assert arc.detour.finished and arc.detour.rejoined
        side = "outer" if p.offset>0 else "inner"
        tag = direction+"_"+side
        sign = 1 if direction=="ccw" else -1
        goal = (2.5-2.5*math.cos(5.2/2.5),-sign*2.5*math.sin(5.2/2.5))
        err = math.dist(arc.pose[:2], goal)
        max_track = max(abs(r["target"] - r["radius"]) for r in trace)
        travel = sum((r["left"]+r["right"])*.1/20 for r in trace)
        # Nominal projection s uses the axle's polar angle, actual travel integrates both wheels.
        runs.append(dict(run=tag,**p.describe(),inner_clear_cm=spec["inner_clear_cm"],
                         outer_clear_cm=outer,final_progress_cm=round(arc.detour.s*100,2),
                         travel_cm=round(travel,2),max_radial_error_cm=round(100*max_track,2),
                         goal_error_cm=round(100*err,2),rejoined=int(arc.detour.rejoined),
                         stopped=int(arc.detour.finished)))
        for r in trace:
            samples.append(dict(run=tag,**{k:(round(v,6) if isinstance(v,float) else v) for k,v in r.items()}))
        print(tag,"travel / max error / goal error (cm)",round(travel,2),round(100*max_track,2),round(100*err,2))
for name,rows in (("detour_simulation.csv",runs),("detour_trace.csv",samples)):
    with (folder/name).open("w",newline="",encoding="utf-8-sig") as handle:
        writer=csv.DictWriter(handle,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
