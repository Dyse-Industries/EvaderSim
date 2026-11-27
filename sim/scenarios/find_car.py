"""Find-the-car, one placement: spawn the car, launch and arm the quad, climb to the
hover altitude, hold while the companion reports, land, score.

Gazebo, both SITL instances, the truth logger and the companion run as separate services;
this scenario only talks MAVLink and gz services and reads their records.

    python3 -m scenarios.find_car --case P1
"""
import argparse
import math
import subprocess
import sys
import time

from eval.find_car import HOVER_ALT_M, PLACEMENTS, SETTLE_S, WINDOW_S, controls, diagnostics, evaluate
from harness import mav
from harness.record import load, write_json
from harness.wait import gz_world_up, tcp_up


def wait_for(pred, timeout):
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        time.sleep(1)
    return False


def spawn_car(p):
    yaw_enu = math.pi / 2 - math.radians(p["yaw_deg"])
    req = (f'sdf_filename: "model://evasive_car", name: "car", pose: {{position: {{x: {p["e"]}, '
           f'y: {p["n"]}, z: 0.02}}, orientation: {{z: {math.sin(yaw_enu / 2)}, w: {math.cos(yaw_enu / 2)}}}}}')
    return subprocess.run(["gz", "service", "-s", "/world/air_ground/create", "--reqtype",
                           "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean", "--timeout", "5000",
                           "--req", req], capture_output=True, text=True).stdout.strip()


def fly(m, est_path, log):
    mav.set_interval(m, 33, 200000)
    t0 = time.time()
    armed = False
    while time.time() - t0 < 300 and not armed:
        mav.set_mode(m, 4)
        armed = mav.arm(m, True) == 0
        if not armed:
            time.sleep(3)
    log["armed"] = armed
    print(f"scenario: armed={armed} after {time.time() - t0:.0f} s", flush=True)
    if not armed:
        return
    mav.command(m, 22, 0, 0, 0, 0, 0, 0, HOVER_ALT_M)
    while time.time() - t0 < 600:
        g = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2)
        if g and g.relative_alt / 1000 > HOVER_ALT_M - 0.5:
            log["reached_alt"] = True
            print(f"scenario: reached {g.relative_alt / 1000:.1f} m", flush=True)
            break
    end = time.time() + 600
    while time.time() < end:  # hold until the companion has covered the evaluation window
        hi = [r for r in load(est_path) if "n" in r and r["quad_ned"][2] < -(HOVER_ALT_M - 0.5)]
        if hi and hi[-1]["sim_time"] - hi[0]["sim_time"] > SETTLE_S + WINDOW_S:
            break
        span = hi[-1]["sim_time"] - hi[0]["sim_time"] if hi else 0.0
        print(f"scenario: holding, fixes at altitude={len(hi)} span={span:.1f}/{SETTLE_S + WINDOW_S:.0f} s", flush=True)
        time.sleep(2)
    print("scenario: landing", flush=True)
    mav.set_mode(m, 9)  # LAND


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", required=True, choices=[p["id"] for p in PLACEMENTS])
    ap.add_argument("--out", default="results/find_car")
    a = ap.parse_args()
    p = next(p for p in PLACEMENTS if p["id"] == a.case)
    d = f"{a.out}/{p['id']}"
    est, tru = f"{d}/estimates.jsonl", f"{d}/truth.jsonl"

    if not wait_for(lambda: gz_world_up("air_ground"), 300):
        print("Gazebo world did not come up", file=sys.stderr)
        return 2
    print("scenario: Gazebo world up, spawning car", p, flush=True)
    log = {"spawn": spawn_car(p)}
    print("scenario: spawn reply", log["spawn"] or "<none>", flush=True)
    wait_for(lambda: tcp_up("127.0.0.1", 5770), 120)
    rover = mav.connect("tcp:127.0.0.1:5770")  # rover SITL boots only once its first port is connected
    wait_for(lambda: tcp_up("127.0.0.1", 5760), 120)
    copter = mav.connect("tcp:127.0.0.1:5760")
    print("scenario: rover and copter connected, arming", flush=True)
    fly(copter, est, log)
    rover.close(); copter.close()

    estimates, truth = load(est), load(tru)
    res = {"case": p, "armed": log.get("armed"), "reached_alt": log.get("reached_alt", False),
           "spawn": log["spawn"], "n_images_logged": len(estimates)}
    res.update(evaluate(estimates, truth))
    res["diagnostics"] = diagnostics(estimates, truth)
    res["controls"] = controls(truth)
    write_json(f"{d}/case.json", res)
    print("scenario: result", res, flush=True)
    return 0 if res["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
