"""Probe ArduRover GUIDED behaviour with no position/velocity estimate.

Observes mode-change acceptance (disarmed / armed), arming result, EKF flags, servo
outputs and truth motion (SIMSTATE, read here only) while streaming SET_ATTITUDE_TARGET
(yaw rate 0.3 rad/s, thrust 0.5) at 20 Hz.

    python3 -m scenarios.probe_guided_nogps --url tcp:127.0.0.1:5760 --out results/probe_guided_nogps/run.json
"""
import argparse
import json
import math
import time

from harness import mav
from harness.record import write_json

GUIDED, MANUAL, HOLD, ACRO = 15, 0, 4, 1


def snapshot(last):
    d = {}
    if "EKF_STATUS_REPORT" in last:
        f = last["EKF_STATUS_REPORT"].flags
        d["ekf_flags"] = f
        d["ekf_horiz_vel"] = bool(f & 2); d["ekf_horiz_pos_rel"] = bool(f & 8); d["ekf_horiz_pos_abs"] = bool(f & 16)
    if "SERVO_OUTPUT_RAW" in last:
        s = last["SERVO_OUTPUT_RAW"]; d["servo1_steer"] = s.servo1_raw; d["servo3_thr"] = s.servo3_raw
    if "SIMSTATE" in last:
        s = last["SIMSTATE"]; d["truth_lat"] = s.lat; d["truth_lng"] = s.lng; d["truth_yaw_deg"] = round(math.degrees(s.yaw), 1)
    if "LOCAL_POSITION_NED" in last:
        p = last["LOCAL_POSITION_NED"]; d["est_vx"] = round(p.vx, 3); d["est_vy"] = round(p.vy, 3)
    if "VFR_HUD" in last:
        d["est_groundspeed"] = round(last["VFR_HUD"].groundspeed, 3)
    if "ATTITUDE" in last:
        d["est_yaw_deg"] = round(math.degrees(last["ATTITUDE"].yaw), 1)
        d["est_yawrate_dps"] = round(math.degrees(last["ATTITUDE"].yawspeed), 1)
    return d


def truth_dist(a, b):
    if "truth_lat" not in a or "truth_lat" not in b:
        return None
    dn = (b["truth_lat"] - a["truth_lat"]) * 1e-7 * 111319.5
    de = (b["truth_lng"] - a["truth_lng"]) * 1e-7 * 111319.5 * math.cos(math.radians(a["truth_lat"] * 1e-7))
    return round(math.hypot(dn, de), 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="tcp:127.0.0.1:5760")
    ap.add_argument("--out", default="results/probe_guided_nogps/run.json")
    ap.add_argument("--duration", type=float, default=8.0, help="command-stream seconds")
    a = ap.parse_args()

    m = mav.connect(a.url, source_system=191, timeout=60)
    t0 = time.time()
    log = {"target_system": m.target_system, "events": []}

    def ev(name, **kw):
        kw["t"] = round(time.time() - t0, 2); kw["name"] = name
        log["events"].append(kw); print(json.dumps(kw), flush=True)

    def text(s):
        ev("statustext", text=s)

    def drain(dur):
        return mav.pump(m, dur, on_text=text)

    def set_mode(mode):
        r = mav.set_mode(m, mode); drain(0.5); return r

    def arm(v):
        r = mav.arm(m, v); drain(0.5); return r

    m.mav.request_data_stream_send(m.target_system, m.target_component, 0, 10, 1)
    for msgid in (193, 36, 164, 32, 74, 30):
        mav.set_interval(m, msgid, 100000)
    ev("boot_wait"); ev("baseline", **snapshot(drain(20)))

    ev("set_manual", result=set_mode(MANUAL))
    ev("arm_in_manual", result=arm(True), mode=mav.mode_now(m))
    ev("guided_while_armed", result=set_mode(GUIDED), mode=mav.mode_now(m))
    ev("acro_while_armed", result=set_mode(ACRO), mode=mav.mode_now(m))
    set_mode(MANUAL); ev("disarm", result=arm(False))

    ev("guided_while_disarmed", result=set_mode(GUIDED), mode=mav.mode_now(m))
    ev("arm_in_guided", result=arm(True), mode=mav.mode_now(m))
    before = snapshot(drain(1.0)); ev("pre_cmd", **before)

    mask = 0b00000011  # ignore roll and pitch rate; use body yaw rate and thrust
    samples = []
    t_end = time.time() + a.duration; nxt = time.time()
    while time.time() < t_end:
        if time.time() >= nxt:
            m.mav.set_attitude_target_send(0, m.target_system, m.target_component, mask, [1, 0, 0, 0], 0, 0, 0.3, 0.5)
            nxt += 0.05
        last = drain(0.01)
        if last.get("SERVO_OUTPUT_RAW") or last.get("SIMSTATE"):
            samples.append(snapshot(last))
    after = snapshot(drain(0.5))
    ev("post_cmd", **after, truth_moved_m=truth_dist(before, after), mode=mav.mode_now(m))
    s3 = [s["servo3_thr"] for s in samples if "servo3_thr" in s]
    s1 = [s["servo1_steer"] for s in samples if "servo1_steer" in s]
    ev("cmd_window_summary", servo3_min=min(s3, default=None), servo3_max=max(s3, default=None),
       servo1_min=min(s1, default=None), servo1_max=max(s1, default=None), n=len(samples))

    t_stop = time.time(); stop = drain(4.0)
    ev("after_stream_stop", **snapshot(stop), mode=mav.mode_now(m), since_stop_s=round(time.time() - t_stop, 1))
    set_mode(HOLD); ev("disarm_end", result=arm(False))
    log["samples"] = samples
    write_json(a.out, log)


if __name__ == "__main__":
    main()
