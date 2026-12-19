"""Run locally with python -B replay.py. Read old logs, never open a device."""
import csv
import math
from pathlib import Path
import sys
from types import ModuleType

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"hardware/console"))
sys.modules["serial"] = ModuleType("serial")  # No real serial interface in this replay.
from roomba import MM_PER_TICK, WHEEL_SPAN_MM, WheelFeedback, wheel_delta


def model(seconds, rates, tau, feedback):
    # Hypothetical first-order wheel response, time constant tau in seconds.
    # The old CSV lacks raw UART writes. Assume a 75 mm/s input for this model.
    ctrl = WheelFeedback()
    dt = .02
    response = 1-math.exp(-dt/tau) if tau else 1.
    travel, speed = [0.,0.], [0.,0.]
    demand = (75,75)
    for n in range(round(seconds/dt)):
        counts = tuple(round(d/MM_PER_TICK)%65536 for d in travel)
        command = demand
        if feedback:
            ctrl.observe(n*dt,counts)
            if ctrl.fault:
                raise RuntimeError(ctrl.fault)
            command = ctrl.command("forward",demand,n*dt,counts)
            assert all(0 < v <= 75 for v in command)
        for i in (0,1):
            speed[i] += (command[i]*rates[i]/75-speed[i])*response
            travel[i] += speed[i]*dt
    return sum(travel)/2, math.degrees((travel[1]-travel[0])/WHEEL_SPAN_MM)


def main():
    path = next((ROOT/"outputs/experiment_review_20261206/raw").glob("20261206T203141Z-*.csv"))
    with path.open(encoding="utf-8-sig") as src:
        rows = [r for r in csv.DictReader(src) if r["row_type"]=="sample"]
    print("Recorded data. Wheel movement is encoder-based, not ground truth.")
    for name,lo,hi in (("follow 4",218.3,232.9),("forward A",526.1,534.6),
                       ("forward B",536.5,541.9),("arc alignment",346.8,349.0)):
        group = [r for r in rows if lo <= round(float(r["elapsed_s"]),1) <= hi]
        assert len({r["odom_epoch"] for r in group})==1 and all(r["base_online"]=="1" for r in group)
        a,b = group[0],group[-1]
        def counts(r):
            return int(r["encoder_left"]),int(r["encoder_right"])
        def stamp(r):
            return float(r["odom_stamp_s"])
        dt = stamp(b)-stamp(a)
        distances = wheel_delta(counts(a),counts(b))
        rates = [v/dt for v in distances]
        yaw = math.degrees((distances[1]-distances[0])/WHEEL_SPAN_MM)
        wheel = int(b["travel_mm"])-int(a["travel_mm"])
        requested = sum((stamp(y)-stamp(x))*(abs(int(x["wheel_cmd_left_mm_s"]))+
                         abs(int(x["wheel_cmd_right_mm_s"])))/2 for x,y in zip(group,group[1:]))
        print(f"{name}: {dt:.3f} s, OI request integral {requested:.1f} mm, wheel travel {wheel} mm,"
              f" encoder rates {rates[0]:.2f}/{rates[1]:.2f} mm/s, encoder yaw {yaw:.2f} deg")
        if name.startswith("forward"):
            for tau in (0,.12,.25):
                old = model(dt,rates,tau,False)
                new = model(dt,rates,tau,True)
                print(f"  MODEL ONLY tau={tau:.2f} s | center travel {old[0]:.1f} -> {new[0]:.1f} mm"
                      f" | yaw {old[1]:.2f} -> {new[1]:.2f} deg")


if __name__=="__main__":
    main()
