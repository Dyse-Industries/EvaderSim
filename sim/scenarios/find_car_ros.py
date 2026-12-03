"""Find the car with the ROS companion flying the quad, one placement: spawn the car, hold
the SITL GCS ports, and observe while the companion's goal server launches, holds and
lands the quad. Scored with the find-car evaluator.

    python3 -m scenarios.find_car_ros --case 2m_north --out results/ros-find-car

The goal is sent by the operator service, not by this scenario. Every step has a harness
timeout; a step that runs out of time is recorded as NO VERDICT with the step it stopped in.
"""
import argparse
import sys
import time

from eval.find_car import HOVER_ALT_M, PLACEMENTS, controls, diagnostics, evaluate, mission
from harness import mav
from harness.record import load, write_json
from harness.wait import gz_world_up, tcp_up
from scenarios.find_car import last_sim_time, spawn_car, wait_for

ARM_LIMIT_S, FLIGHT_LIMIT_S = 400, 900   # harness timeouts (wall seconds), not criteria


def observe(copter, rover, tru_path, log):
    """Follow the copter from GCS heartbeats until it has armed, climbed and disarmed."""
    t0 = time.time()
    log["step"] = "arm"
    while time.time() - t0 < FLIGHT_LIMIT_S:
        rover.mav.heartbeat_send(6, 8, 0, 0, 0)
        copter.mav.heartbeat_send(6, 8, 0, 0, 0)
        while rover.recv_match(blocking=False):
            pass
        msg = copter.recv_match(type=["HEARTBEAT", "GLOBAL_POSITION_INT"], blocking=True, timeout=1)
        if msg is None:
            continue
        if msg.get_type() == "HEARTBEAT" and (msg.get_srcSystem(), msg.get_srcComponent()) == (1, 1):
            armed = bool(msg.base_mode & 128)
            if armed and not log.get("armed"):
                log["armed"] = True
                log["step"] = "climb"
                print(f"scenario: armed after {time.time() - t0:.0f} s", flush=True)
            elif not armed and log.get("armed"):
                log["step"] = "done" if log.get("reached_alt") else log["step"]
                print("scenario: disarmed", flush=True)
                return
        elif msg.get_type() == "GLOBAL_POSITION_INT" and log.get("armed") and not log.get("reached_alt"):
            if msg.relative_alt / 1000 > HOVER_ALT_M - 0.5:
                log["reached_alt"] = True
                log["alt_sim_time"] = last_sim_time(tru_path)
                log["step"] = "hold"
                print(f"scenario: reached {msg.relative_alt / 1000:.1f} m", flush=True)
        if not log.get("armed") and time.time() - t0 > ARM_LIMIT_S:
            log["armed"] = False
            return


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", required=True, choices=[p["id"] for p in PLACEMENTS])
    ap.add_argument("--out", default="results/ros-find-car")
    a = ap.parse_args()
    p = next(p for p in PLACEMENTS if p["id"] == a.case)
    d = f"{a.out}/{p['id']}"
    est, tru = f"{d}/estimates.jsonl", f"{d}/truth.jsonl"

    log = {"step": "gz", "spawn": None}
    try:
        if wait_for(lambda: gz_world_up("air_ground"), 300):
            log["spawn"] = spawn_car(p)
            print("scenario: spawn reply", log["spawn"] or "<none>", flush=True)
            log["step"] = "connect"
            if wait_for(lambda: tcp_up("127.0.0.1", 5770), 120):
                rover = mav.connect("tcp:127.0.0.1:5770")  # each SITL boots only once SERIAL0 is connected
                if wait_for(lambda: tcp_up("127.0.0.1", 5760), 120):
                    copter = mav.connect("tcp:127.0.0.1:5760")
                    mav.set_interval(copter, 33, 200000)
                    print("scenario: rover and copter connected, waiting for the companion", flush=True)
                    observe(copter, rover, tru, log)
                    copter.close()
                rover.close()
    except Exception as exc:              # recorded, not hidden
        log["error"] = repr(exc)
    hung_at = None if log["step"] == "done" or log.get("armed") is False else log["step"]

    estimates, truth = load(est), load(tru)
    res = {"case": p, "hung_at": hung_at, "spawn": log["spawn"], "n_images_logged": len(estimates),
           "flown_by": "companion goal server",
           "estimated_by": "ROS nodes beacon_detector and ugv_estimator, recorded by harness/ros_estimates.py"}
    m = mission(estimates, log)
    res["mission"] = m
    res.update(evaluate(estimates, truth, p))
    res["accuracy"] = {k: res[k] for k in list(res) if k not in ("case", "hung_at", "spawn", "n_images_logged",
                                                               "flown_by", "estimated_by", "mission")}
    res["verdicts"] = ({"mission": f"NO VERDICT (hung at {hung_at})", "accuracy": f"NO VERDICT (hung at {hung_at})"}
                       if hung_at else {"mission": m["verdict"], "accuracy": res["verdict"]})
    res["diagnostics"] = diagnostics(estimates, truth)
    res["controls"] = controls(truth, p)
    write_json(f"{d}/case.json", res)
    print("scenario: result", res, flush=True)
    return 3 if hung_at else 0


if __name__ == "__main__":
    sys.exit(main())
