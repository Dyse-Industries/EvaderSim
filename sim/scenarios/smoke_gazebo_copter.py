"""Gazebo + ArduCopter SITL loop smoke test.

Arms in GUIDED, commands a takeoff, lands, and records relative altitude and motor
outputs. Shows only that actuator outputs reach Gazebo and the resulting motion returns
to SITL; it does not assess flight performance.

    python3 -m scenarios.smoke_gazebo_copter --url tcp:127.0.0.1:5760 --out results/smoke_gazebo_copter/run.json
"""
import argparse
import json
import time

from harness import mav
from harness.record import write_json


def sample(last):
    d = {}
    if "GLOBAL_POSITION_INT" in last:
        d["rel_alt_m"] = last["GLOBAL_POSITION_INT"].relative_alt / 1000
    if "SERVO_OUTPUT_RAW" in last:
        s = last["SERVO_OUTPUT_RAW"]; d["motors"] = [s.servo1_raw, s.servo2_raw, s.servo3_raw, s.servo4_raw]
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="tcp:127.0.0.1:5760")
    ap.add_argument("--out", default="results/smoke_gazebo_copter/run.json")
    ap.add_argument("--alt", type=float, default=5.0)
    a = ap.parse_args()

    m = mav.connect(a.url, source_system=191)
    t0 = time.time(); log = []

    def rec(**kw):
        kw["t"] = round(time.time() - t0, 2); log.append(kw); print(json.dumps(kw), flush=True)

    def pump(dur):
        return mav.pump(m, dur, on_text=lambda s: rec(text=s))

    for msgid in (33, 36):
        mav.set_interval(m, msgid, 200000)
    pump(30)
    mav.set_mode(m, 4)
    pump(1)
    result = None
    for _ in range(40):  # up to ~2 min for GPS and EKF to settle
        result = mav.arm(m, True)
        if result == 0:
            break
        pump(3)
    rec(event="arm", result=result)
    rec(event="takeoff", result=mav.command(m, 22, 0, 0, 0, 0, 0, 0, a.alt))
    for _ in range(20):
        rec(**sample(pump(1)))
    mav.set_mode(m, 9)
    for _ in range(15):
        rec(**sample(pump(1)))
    write_json(a.out, log)


if __name__ == "__main__":
    main()
