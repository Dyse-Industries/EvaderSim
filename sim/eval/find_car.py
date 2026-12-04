"""Find-the-car scoring. Pure functions of the estimate and truth record lists.

Two results per placement. Mission: armed, reached the hover altitude, acquired a fix there;
acquisition time and fix fraction are measured, their criteria are open. Accuracy
criterion: over the evaluation window, the RMS north error and the RMS east error are each
within the 1-sigma bound of the camera localization sizing (eval/budget.py, evaluated at the
case's placement), and the RMS heading error is within 3 deg (the SITL guide's static projection test). The 0.1 m
every-fix line it replaces was a placeholder. A case with no beacon fix fails. The set
verdict covers the full declared placement set. The evaluator is checked with a positive
control (truth as estimates, must pass) and a negative control (estimates offset 0.2 m
north, must fail).

The accuracy bound is a placeholder: its angular input (eval/budget.py SIGMA_THETA_DEG) is the
sizing inversion at the old 0.1 m line, not a sourced value.
"""
import bisect
import math

from eval.budget import bound_for

HEADING_TOL_DEG = 3.0            # heading bound of the SITL guide's static projection test
HOVER_ALT_M = 15.0               # hover altitude of the SITL guide's static projection test
SETTLE_S = 5.0                   # sim seconds after reaching altitude before evaluation
WINDOW_S = 20.0                  # sim seconds of estimates evaluated

# Declared placement set (car reference point, local NED, metres / degrees).
PLACEMENTS = [
    {"id": "2m_north", "n": 2.0, "e": 0.0, "yaw_deg": 0},
    {"id": "3m_east", "n": 0.0, "e": 3.0, "yaw_deg": 90},
    {"id": "2m_south_2m_west", "n": -2.0, "e": -2.0, "yaw_deg": 180},
    {"id": "1m_north_3m_west", "n": 1.0, "e": -3.0, "yaw_deg": 270},
]


def truth_at(truth, t, name):
    times = [r["sim_time"] for r in truth]
    i = min(max(bisect.bisect_left(times, t), 0), len(truth) - 1)
    if i > 0 and abs(times[i - 1] - t) < abs(times[i] - t):
        i -= 1
    return truth[i].get(name), truth[i]["sim_time"]


def wrap_deg(d):
    return math.degrees(math.atan2(math.sin(d), math.cos(d)))


def rms(xs):
    return math.sqrt(sum(x * x for x in xs) / len(xs))


def evaluate(estimates, truth, case):
    """Return the verdict dict for one case. Pure function of the record lists and the placement."""
    tol = bound_for(HOVER_ALT_M, case["n"], case["e"])
    fixes = [r for r in estimates if "n" in r and r["quad_ned"][2] < -(HOVER_ALT_M - 0.5)]
    if not fixes:
        return {"verdict": "FAIL", "reason": "no beacon fix at hover altitude", "n_fixes": 0}
    t0 = fixes[0]["sim_time"] + SETTLE_S
    win = [r for r in fixes if t0 <= r["sim_time"] <= t0 + WINDOW_S]
    if not win:
        return {"verdict": "FAIL", "reason": "no beacon fix in evaluation window", "n_fixes": 0}
    errs = []
    for r in win:
        car, _ = truth_at(truth, r["sim_time"], "car")
        errs.append((r["n"] - car["n"], r["e"] - car["e"], wrap_deg(r["heading_rad"] - car["yaw_ned"])))
    rms_n, rms_e, rms_h = (rms([e[i] for e in errs]) for i in range(3))
    ok = rms_n <= tol and rms_e <= tol and rms_h <= HEADING_TOL_DEG
    return {"verdict": "PASS" if ok else "FAIL", "n_fixes": len(win),
            "pos_tol_1sigma_m": round(tol, 4), "heading_tol_deg": HEADING_TOL_DEG,
            "rms_err_n_m": round(rms_n, 4), "rms_err_e_m": round(rms_e, 4), "rms_err_heading_deg": round(rms_h, 3),
            "max_abs_err_n_m": round(max(abs(e[0]) for e in errs), 4),
            "max_abs_err_e_m": round(max(abs(e[1]) for e in errs), 4),
            "mean_err_n_m": round(sum(e[0] for e in errs) / len(errs), 4),
            "mean_err_e_m": round(sum(e[1] for e in errs) / len(errs), 4)}


def diagnostics(estimates, truth):
    """Quad EKF position error and heading error over the same window (not part of the verdict)."""
    fixes = [r for r in estimates if "n" in r and r["quad_ned"][2] < -(HOVER_ALT_M - 0.5)]
    if not fixes:
        return {}
    qe, he = [], []
    for r in fixes:
        q, _ = truth_at(truth, r["sim_time"], "iris")
        car, _ = truth_at(truth, r["sim_time"], "car")
        if q:
            qe.append(math.hypot(r["quad_ned"][0] - q["n"], r["quad_ned"][1] - q["e"]))
        if car:
            d = r["heading_rad"] - car["yaw_ned"]
            he.append(abs(math.degrees(math.atan2(math.sin(d), math.cos(d)))))
    return {"quad_ekf_horiz_err_max_m": round(max(qe), 4) if qe else None,
            "heading_err_max_deg": round(max(he), 2) if he else None,
            "range_m_mean": mean_range(fixes)}


def mean_range(fixes):
    """Mean PnP range over the estimates that had a pose fix (the filter also publishes without one)."""
    ranges = [r["range_m"] for r in fixes if r.get("range_m") is not None]
    return round(sum(ranges) / len(ranges), 3) if ranges else None


def controls(truth, case):
    """Positive control: truth as estimates must PASS. Negative: +0.2 m north offset must FAIL."""
    rows = [r for r in truth if "car" in r and "iris" in r]
    pos = [{"sim_time": r["sim_time"], "n": r["car"]["n"], "e": r["car"]["e"],
            "heading_rad": r["car"]["yaw_ned"], "quad_ned": [0, 0, -HOVER_ALT_M]} for r in rows]
    neg = [dict(p, n=p["n"] + 0.2) for p in pos]
    return {"positive_control": evaluate(pos, truth, case)["verdict"],
            "negative_control": evaluate(neg, truth, case)["verdict"]}


def mission(estimates, log):
    """Mission: the launch sequence. Measures only beyond the binary steps (criteria open)."""
    at_alt = [r for r in estimates if "quad_ned" in r and r["quad_ned"][2] < -(HOVER_ALT_M - 0.5)]
    fixes = [r for r in at_alt if "n" in r]
    res = {"armed": bool(log.get("armed")), "reached_alt": bool(log.get("reached_alt")),
           "fix_at_alt": bool(fixes)}
    t_alt = log.get("alt_sim_time")
    if fixes and t_alt is not None:
        res["time_alt_to_first_fix_s"] = round(fixes[0]["sim_time"] - t_alt, 3)
    if fixes:
        t1 = fixes[0]["sim_time"] + SETTLE_S
        win = [r for r in estimates if t1 <= r["sim_time"] <= t1 + WINDOW_S]
        if win:
            res["fix_fraction_in_window"] = round(sum(1 for r in win if "n" in r) / len(win), 4)
    res["verdict"] = "PASS" if res["armed"] and res["reached_alt"] and res["fix_at_alt"] else "FAIL"
    res["criteria_open"] = ["time_alt_to_first_fix_s", "fix_fraction_in_window"]
    return res
