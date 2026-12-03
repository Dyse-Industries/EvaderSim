"""Smoke test scoring. Pure function of the truth and estimate records and the scenario log.

Checks (all yes/no):
  world_up        the Gazebo world is up
  heartbeats      heartbeats from the copter (SYSID 1), the rover (2) and the companion (191)
  camera_images   bore camera images reach the companion
  truth_records   the truth log holds both the quad and the car
  copter_hop      the copter arms, climbs, lands and disarms, and its true height follows
  car_drives      the car moves under RC override with no position estimate
  beacon_fix      the companion produces a beacon fix
  run_completed   every step finished within its harness timeout (otherwise NO VERDICT)

Moved (copter height, car position): displacement within DRIVE_LIMIT_S sim seconds of the
command exceeds the find-the-car position bound at the smoke placement (choice of
2026-11-30: time limit 5 s, movement = position tolerance).
"""
import math

from eval.budget import bound_for
from eval.find_car import HOVER_ALT_M

DRIVE_LIMIT_S = 5.0
HOP_ALT_M = 10.0          # scenario input: high enough that the parked car is inside the bore footprint
SYSIDS = {"copter": 1, "rover": 2, "companion": 191}


def displacement(rows, name, t0, keys):
    """Max displacement of `name` from its pose at t0, within DRIVE_LIMIT_S of t0."""
    rows = [r for r in rows if name in r]
    if t0 is None or not rows:
        return 0.0
    start = min(rows, key=lambda r: abs(r["sim_time"] - t0))[name]
    win = [r[name] for r in rows if t0 <= r["sim_time"] <= t0 + DRIVE_LIMIT_S]
    return max((math.sqrt(sum((p[k] - start[k]) ** 2 for k in keys)) for p in win), default=0.0)


def evaluate(truth, estimates, log):
    case = log["case"]
    tol = bound_for(HOVER_ALT_M, case["n"], case["e"])
    seen = set(log.get("heartbeat_sysids", []))
    car_disp = displacement(truth, "car", log.get("drive_start_sim_time"), ("n", "e"))
    quad_rise = displacement(truth, "iris", log.get("climb_start_sim_time"), ("d",))
    checks = {
        "world_up": bool(log.get("gz_up")),
        "heartbeats": all(s in seen for s in SYSIDS.values()),
        "camera_images": len(estimates) > 0,
        "truth_records": any("iris" in r for r in truth) and any("car" in r for r in truth),
        "copter_hop": bool(log.get("copter_armed") and log.get("copter_reached_hop")
                   and log.get("copter_landed_disarmed")) and quad_rise > tol,
        "car_drives": bool(log.get("rover_armed")) and car_disp > tol,
        "beacon_fix": any("n" in r for r in estimates),
        "run_completed": not log.get("hung_at"),
    }
    res = {"checks": checks, "move_tol_m": round(tol, 4), "drive_limit_s": DRIVE_LIMIT_S,
           "car_max_disp_m": round(car_disp, 4), "quad_max_rise_m": round(quad_rise, 4),
           "heartbeat_sysids": sorted(seen), "n_images": len(estimates),
           "n_fixes": sum(1 for r in estimates if "n" in r)}
    if log.get("hung_at"):
        verdict = f"NO VERDICT (hung at {log['hung_at']})"
    else:
        verdict = "PASS" if all(checks.values()) else "FAIL"
    res["verdicts"] = {"smoke": verdict}
    return res


def controls(log):
    """Positive control: a synthetic run with every check met must PASS.
    Negative control: the same run with the car parked must FAIL."""
    c = log["case"]
    t0 = 100.0
    good = {"case": c, "gz_up": True, "heartbeat_sysids": list(SYSIDS.values()),
            "copter_armed": True, "copter_reached_hop": True, "copter_landed_disarmed": True,
            "rover_armed": True, "climb_start_sim_time": t0, "drive_start_sim_time": t0}
    moving = [{"sim_time": t0 + k / 10, "iris": {"d": -k / 10},
               "car": {"n": c["n"] + k / 10, "e": c["e"]}} for k in range(60)]
    parked = [dict(r, car={"n": c["n"], "e": c["e"]}) for r in moving]
    est = [{"sim_time": t0, "n": c["n"], "e": c["e"]}]
    return {"positive_control": evaluate(moving, est, good)["verdicts"]["smoke"],
            "negative_control": evaluate(parked, est, good)["verdicts"]["smoke"]}
