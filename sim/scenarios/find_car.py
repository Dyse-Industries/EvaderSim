"""Find the car, one placement: spawn the car, launch and arm the quad, climb to the
hover altitude, hold while the companion reports, land, score.

Gazebo, both SITL instances, the truth logger and the companion run as separate services;
this scenario only talks MAVLink and gz services and reads their records.

    python3 -m scenarios.find_car --case 2m_north --out results/find_car

Every step has a harness timeout; a step that runs out of time ends the run, recorded as
NO VERDICT with the step it stopped in.
"""
import argparse
import math
import subprocess
import sys
import time

from eval.find_car import HOVER_ALT_M, PLACEMENTS, SETTLE_S, WINDOW_S, controls, diagnostics, evaluate, mission
from harness import mav
from harness.awake import AwakeClock
from harness.record import load, write_json
from harness.wait import gz_world_up, tcp_up


def wait_for(pred, timeout):
    clock = AwakeClock()
    while clock.elapsed() < timeout:
        if pred():
            return True
        time.sleep(1)
    return False


def spawn_car(p):
    yaw_enu = math.pi / 2 - math.radians(p["yaw_deg"])
    req = (f'sdf_filename: "model://evadersim_car", name: "car", pose: {{position: {{x: {p["e"]}, '
           f'y: {p["n"]}, z: 0.02}}, orientation: {{z: {math.sin(yaw_enu / 2)}, w: {math.cos(yaw_enu / 2)}}}}}')
    return subprocess.run(["gz", "service", "-s", "/world/air_ground/create", "--reqtype",
                           "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean", "--timeout", "5000",
                           "--req", req], capture_output=True, text=True).stdout.strip()


ARM_WAIT_S = 300   # harness wait for arming, wall seconds


def last_sim_time(path):
    rows = load(path)
    return rows[-1]["sim_time"] if rows else None


def fly(m, est_path, tru_path, log):
    mav.set_interval(m, 33, 200000)
    log["step"] = "arm"
    sim_start = last_sim_time(tru_path) or 0.0
    clock = AwakeClock()
    armed = False
    while clock.elapsed() < ARM_WAIT_S and not armed:
        mav.set_mode(m, 4)
        armed = mav.arm(m, True) == 0
        if not armed:
            time.sleep(3)
    log["armed"] = armed
    print(f"scenario: armed={armed} after {clock.elapsed():.0f} s", flush=True)
    if not armed:
        # A refusal is a result only when the copter had the whole arming wait in sim time;
        # a simulation that froze or crawled through it is a hang.
        sim_elapsed = (last_sim_time(tru_path) or 0.0) - sim_start
        log["arm_wait_sim_s"] = round(sim_elapsed, 1)
        if sim_elapsed < ARM_WAIT_S:
            log["armed"] = None
            log["step"] = f"arm (simulation advanced only {sim_elapsed:.0f} s of {ARM_WAIT_S} s)"
        return
    log["step"] = "climb"
    mav.command(m, 22, 0, 0, 0, 0, 0, 0, HOVER_ALT_M)
    while clock.elapsed() < 600:
        g = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2)
        if g and g.relative_alt / 1000 > HOVER_ALT_M - 0.5:
            log["reached_alt"] = True
            log["alt_sim_time"] = last_sim_time(tru_path)
            print(f"scenario: reached {g.relative_alt / 1000:.1f} m", flush=True)
            break
    if not log.get("reached_alt"):
        return
    log["step"] = "hold"
    hold = AwakeClock()
    while hold.elapsed() < 600:  # hold until the companion has covered the evaluation window
        hi = [r for r in load(est_path) if "n" in r and r["quad_ned"][2] < -(HOVER_ALT_M - 0.5)]
        if hi and hi[-1]["sim_time"] - hi[0]["sim_time"] > SETTLE_S + WINDOW_S:
            log["step"] = "done"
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

    log = {"step": "gz", "spawn": None}
    try:
        if wait_for(lambda: gz_world_up("air_ground"), 300):
            print("scenario: Gazebo world up, spawning car", p, flush=True)
            log["spawn"] = spawn_car(p)
            print("scenario: spawn reply", log["spawn"] or "<none>", flush=True)
            log["step"] = "connect"
            if wait_for(lambda: tcp_up("127.0.0.1", 5770), 120):
                rover = mav.connect("tcp:127.0.0.1:5770")  # rover SITL boots only once its first port is connected
                if wait_for(lambda: tcp_up("127.0.0.1", 5760), 120):
                    copter = mav.connect("tcp:127.0.0.1:5760")
                    print("scenario: rover and copter connected, arming", flush=True)
                    fly(copter, est, tru, log)
                    copter.close()
                rover.close()
    except Exception as exc:              # recorded, not hidden
        log["error"] = repr(exc)
    # An arming refusal is a result (mission FAIL); any other unfinished step is a hang.
    hung_at = None if log["step"] == "done" or log.get("armed") is False else log["step"]

    estimates, truth = load(est), load(tru)
    res = {"case": p, "hung_at": hung_at, "spawn": log["spawn"], "n_images_logged": len(estimates),
           "computer_asleep_s": round(AwakeClock.total_paused_s)}
    m = mission(estimates, log)
    res["mission"] = m
    res.update(evaluate(estimates, truth, p))
    res["accuracy"] = {k: res[k] for k in list(res) if k not in ("case", "hung_at", "spawn", "n_images_logged", "computer_asleep_s", "mission")}
    res["verdicts"] = ({"mission": f"NO VERDICT (hung at {hung_at})", "accuracy": f"NO VERDICT (hung at {hung_at})"}
                    if hung_at else {"mission": m["verdict"], "accuracy": res["verdict"]})
    res["diagnostics"] = diagnostics(estimates, truth)
    res["controls"] = controls(truth, p)
    write_json(f"{d}/case.json", res)
    acc = res["accuracy"]
    print(f"scenario: mission {res['verdicts']['mission']}, accuracy {res['verdicts']['accuracy']}"
          + (f" (RMS error north {acc['rms_err_n_m']} m, east {acc['rms_err_e_m']} m, heading "
             f"{acc['rms_err_heading_deg']} deg; bound {acc['pos_tol_1sigma_m']} m, 3 deg)" if "rms_err_n_m" in acc else "")
          + f"; details in {d}/case.json", flush=True)
    # The verdict belongs to the placement set (eval.sets), not to one case.
    # Exit non-zero only when the run itself did not complete.
    return 3 if hung_at else 0


if __name__ == "__main__":
    sys.exit(main())
