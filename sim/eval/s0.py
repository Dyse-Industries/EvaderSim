"""S0 scoring. Pure function of the truth records and the scenario log.

Car moved: within DRIVE_LIMIT_S sim seconds of the drive start, the car's horizontal
displacement from its start position exceeds the S1 position bound at the S0 placement
(choice of 2026-11-30: time limit 5 s, movement = position tolerance).
Copter hopped: armed, reached HOP_ALT_M, landed and disarmed.
A hung run gets NO VERDICT, with the step it stopped in.
"""
import math

from eval.budget import bound_for
from eval.find_car import HOVER_ALT_M

DRIVE_LIMIT_S = 5.0
HOP_ALT_M = 2.0      # scenario input, not a pass line


def evaluate(truth, log):
    case = log["case"]
    tol = bound_for(HOVER_ALT_M, case["n"], case["e"])
    res = {"move_tol_m": round(tol, 4), "drive_limit_s": DRIVE_LIMIT_S}
    t0 = log.get("drive_start_sim_time")
    rows = [r for r in truth if "car" in r]
    if t0 is not None and rows:
        start = min(rows, key=lambda r: abs(r["sim_time"] - t0))["car"]
        win = [r["car"] for r in rows if t0 <= r["sim_time"] <= t0 + DRIVE_LIMIT_S]
        disp = max((math.hypot(c["n"] - start["n"], c["e"] - start["e"]) for c in win), default=0.0)
        res["car_max_disp_m"] = round(disp, 4)
        res["car_moved"] = disp > tol
    else:
        res["car_moved"] = False
    res["copter_hopped"] = bool(log.get("copter_armed") and log.get("copter_reached_hop")
                                and log.get("copter_landed_disarmed"))
    if log.get("hung_at"):
        res["verdict"] = f"NO VERDICT (hung at {log['hung_at']})"
    else:
        res["verdict"] = "PASS" if res["car_moved"] and res["copter_hopped"] else "FAIL"
    return res


def controls(log):
    """Positive control: a car moving 1 m/s must count as moved. Negative: a parked car must not."""
    t0 = log.get("drive_start_sim_time") or 0.0
    c = log["case"]
    moving = [{"sim_time": t0 + k / 10, "car": {"n": c["n"] + k / 10, "e": c["e"]}} for k in range(60)]
    parked = [{"sim_time": t0 + k / 10, "car": {"n": c["n"], "e": c["e"]}} for k in range(60)]
    probe = {"case": c, "drive_start_sim_time": t0}
    return {"positive_control": evaluate(moving, probe)["car_moved"],
            "negative_control": evaluate(parked, probe)["car_moved"]}
