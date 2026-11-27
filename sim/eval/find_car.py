"""Find-the-car scoring. Pure functions of the estimate and truth record lists.

Criterion (user-supplied): every reported car position is within +/-0.1 m of ground
truth in north and in east. A case with no beacon fix fails. The set verdict covers the
full declared placement set. The evaluator is checked with a positive control (truth
as estimates, must pass) and a negative control (estimates offset 0.2 m north, must fail).

    python3 -m eval.find_car --summary results/find_car
"""
import argparse
import bisect
import json
import math
import os
import sys

TOL_M = 0.1                      # user-supplied acceptance neighborhood radius
HOVER_ALT_M = 15.0               # SIM-1 hover altitude in the simulation guide
SETTLE_S = 5.0                   # sim seconds after reaching altitude before evaluation
WINDOW_S = 20.0                  # sim seconds of estimates evaluated

# Declared placement set (car reference point, local NED, metres / degrees).
PLACEMENTS = [
    {"id": "P1", "n": 2.0, "e": 0.0, "yaw_deg": 0},
    {"id": "P2", "n": 0.0, "e": 3.0, "yaw_deg": 90},
    {"id": "P3", "n": -2.0, "e": -2.0, "yaw_deg": 180},
    {"id": "P4", "n": 1.0, "e": -3.0, "yaw_deg": 270},
]


def truth_at(truth, t, name):
    times = [r["sim_time"] for r in truth]
    i = min(max(bisect.bisect_left(times, t), 0), len(truth) - 1)
    if i > 0 and abs(times[i - 1] - t) < abs(times[i] - t):
        i -= 1
    return truth[i].get(name), truth[i]["sim_time"]


def evaluate(estimates, truth):
    """Return the verdict dict for one case. Pure function of the two record lists."""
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
        errs.append((r["n"] - car["n"], r["e"] - car["e"]))
    max_n = max(abs(e[0]) for e in errs)
    max_e = max(abs(e[1]) for e in errs)
    mean_n = sum(e[0] for e in errs) / len(errs)
    mean_e = sum(e[1] for e in errs) / len(errs)
    ok = max_n <= TOL_M and max_e <= TOL_M
    return {"verdict": "PASS" if ok else "FAIL", "n_fixes": len(win),
            "max_abs_err_n_m": round(max_n, 4), "max_abs_err_e_m": round(max_e, 4),
            "mean_err_n_m": round(mean_n, 4), "mean_err_e_m": round(mean_e, 4)}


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
            "range_m_mean": round(sum(r["range_m"] for r in fixes) / len(fixes), 3)}


def controls(truth):
    """Positive control: truth as estimates must PASS. Negative: +0.2 m north offset must FAIL."""
    rows = [r for r in truth if "car" in r and "iris" in r]
    pos = [{"sim_time": r["sim_time"], "n": r["car"]["n"], "e": r["car"]["e"],
            "quad_ned": [0, 0, -HOVER_ALT_M]} for r in rows]
    neg = [dict(p, n=p["n"] + 0.2) for p in pos]
    return {"positive_control": evaluate(pos, truth)["verdict"],
            "negative_control": evaluate(neg, truth)["verdict"]}



def summarize(cases):
    """Set verdict over per-case results (each as written to case.json)."""
    full_set = sorted(c["case"]["id"] for c in cases) == sorted(p["id"] for p in PLACEMENTS)
    controls_ok = all(c["controls"] == {"positive_control": "PASS", "negative_control": "FAIL"} for c in cases)
    verdict = "PASS" if cases and all(c["verdict"] == "PASS" for c in cases) else "FAIL"
    if not full_set:
        verdict += " (not a verdict: partial placement set)"
    elif not controls_ok:
        verdict += " (not a verdict: evaluator controls failed)"
    return {"criterion": f"|err_n| and |err_e| <= {TOL_M} m for every fix", "hover_alt_m": HOVER_ALT_M,
            "set_verdict": verdict, "cases": cases}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--summary", required=True, help="directory holding <case>/case.json")
    a = ap.parse_args()
    cases = []
    for p in PLACEMENTS:
        path = os.path.join(a.summary, p["id"], "case.json")
        if os.path.exists(path):
            with open(path) as f:
                cases.append(json.load(f))
    s = summarize(cases)
    with open(os.path.join(a.summary, "summary.json"), "w") as f:
        json.dump(s, f, indent=1)
    print(json.dumps({"set_verdict": s["set_verdict"],
                      "cases": {c["case"]["id"]: c["verdict"] for c in cases}}, indent=1))
    return 0 if s["set_verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
