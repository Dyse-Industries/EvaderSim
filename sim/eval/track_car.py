"""Moving-car tracking scoring. Pure functions of the estimate and truth record lists.

Measures how well the ROS car estimate tracks a car driven along a declared route while the
companion flies the quad: position and heading errors against Gazebo truth at each
fix's own stamp, the along-track and cross-track split of the error while the car moves, the
time shift that best lines the estimate up with truth, and the gaps between fixes.

There is no pass line. The sizing budget (eval/budget.py) assumes a parked car (its
car-motion term is zero), so its bound is shown as a reference only and every accuracy
criterion is open. The evaluator checks itself with controls: truth as estimates (errors
must be zero), truth offset 0.2 m north (mean north error must be 0.2 m), and truth
delayed 0.1 s (best time shift must be 0.1 s).
"""
import bisect
import math

from eval.budget import bound_for

HOVER_ALT_M = 20.0     # companion tracking height; the scenario waits for this before arming the car
SETTLE_S = 5.0         # sim seconds parked at height before the car is armed
MOVING_MPS = 0.2       # truth speed above which a fix counts as moving
GAP_S = 0.5            # ugv_estimator lost_after_s: a longer gap reports lost lock
SHIFTS_S = [round(i * 0.01, 2) for i in range(-30, 31)]

# Declared routes, local NED metres. The car starts at `start` and drives to each waypoint in
# turn, stopping for stop_s sim seconds at each. A 5 m square centred on the launch point keeps
# the car within 3.5 m of the point under the quad (bore view at 20 m: about +/-11.5 m by +/-7.2 m).
SQUARE = [[2.5, -2.5], [2.5, 2.5], [-2.5, 2.5], [-2.5, -2.5]]
ROUTES = [
    {"id": "square_slow", "start": {"n": -2.5, "e": -2.5, "yaw_deg": 0}, "waypoints": SQUARE,
     "speed_mps": 1.5, "stop_s": 3.0},
    {"id": "square_fast", "start": {"n": -2.5, "e": -2.5, "yaw_deg": 0}, "waypoints": SQUARE,
     "speed_mps": 3.0, "stop_s": 3.0},
]


def car_series(truth):
    rows = [r for r in truth if "car" in r]
    return [r["sim_time"] for r in rows], [r["car"] for r in rows]


def car_at(series, t):
    """Truth car pose at sim time t, linearly interpolated (yaw on the short arc); None outside."""
    times, cars = series
    i = bisect.bisect_left(times, t)
    if not times or i == 0 and t < times[0] or i >= len(times):
        return None
    if times[i] == t or i == 0:
        return dict(cars[i])
    a, b = cars[i - 1], cars[i]
    w = (t - times[i - 1]) / (times[i] - times[i - 1])
    dyaw = math.atan2(math.sin(b["yaw_ned"] - a["yaw_ned"]), math.cos(b["yaw_ned"] - a["yaw_ned"]))
    return {"n": a["n"] + w * (b["n"] - a["n"]), "e": a["e"] + w * (b["e"] - a["e"]),
            "yaw_ned": a["yaw_ned"] + w * dyaw}


def velocity_at(series, t, h=0.05):
    a, b = car_at(series, t - h), car_at(series, t + h)
    if a is None or b is None:
        return None
    return ((b["n"] - a["n"]) / (2 * h), (b["e"] - a["e"]) / (2 * h))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rms(xs):
    return math.sqrt(sum(x * x for x in xs) / len(xs)) if xs else None


def mean(xs):
    return sum(xs) / len(xs) if xs else None


def r4(x):
    return None if x is None else round(x, 4)


def errors(fixes, series, shift=0.0):
    """(dn, de, dheading_deg, velocity) for each fix against truth at stamp - shift."""
    out = []
    for f in fixes:
        car = car_at(series, f["sim_time"] - shift)
        if car is None:
            continue
        out.append((f["n"] - car["n"], f["e"] - car["e"],
                    math.degrees(wrap(f["heading_rad"] - car["yaw_ned"])),
                    velocity_at(series, f["sim_time"] - shift)))
    return out


def stats(errs):
    if not errs:
        return {"n_fixes": 0}
    dn, de, dh = [e[0] for e in errs], [e[1] for e in errs], [e[2] for e in errs]
    res = {"n_fixes": len(errs), "rms_err_n_m": r4(rms(dn)), "rms_err_e_m": r4(rms(de)),
           "rms_err_heading_deg": r4(rms(dh)), "mean_err_n_m": r4(mean(dn)), "mean_err_e_m": r4(mean(de)),
           "max_horiz_err_m": r4(max(math.hypot(a, b) for a, b in zip(dn, de))),
           "max_abs_err_heading_deg": r4(max(abs(x) for x in dh))}
    along, cross = [], []
    for a, b, _, v in errs:
        if v and math.hypot(*v) > MOVING_MPS:
            u = (v[0] / math.hypot(*v), v[1] / math.hypot(*v))
            along.append(a * u[0] + b * u[1])
            cross.append(-a * u[1] + b * u[0])
    if along:
        res.update(mean_err_along_track_m=r4(mean(along)), rms_err_along_track_m=r4(rms(along)),
                   mean_err_cross_track_m=r4(mean(cross)), rms_err_cross_track_m=r4(rms(cross)))
    return res


def best_shift(fixes, series):
    """Time shift s (sim s) minimising RMS horizontal error against truth at stamp - s.
    Positive s: the estimate shows where the car was s seconds before the frame stamp."""
    best = None
    for s in SHIFTS_S:
        errs = errors(fixes, series, s)
        if not errs:
            continue
        r = rms([math.hypot(e[0], e[1]) for e in errs])
        if best is None or r < best[1]:
            best = (s, r)
    if best is None:
        return {}
    return {"best_shift_s": best[0], "rms_horiz_err_at_best_shift_m": r4(best[1]),
            "rms_horiz_err_at_zero_shift_m": r4(rms([math.hypot(e[0], e[1]) for e in errors(fixes, series)]))}


def gaps(fixes, t0, t1):
    ts = [t0] + sorted(f["sim_time"] for f in fixes) + [t1]
    g = [b - a for a, b in zip(ts, ts[1:])]
    return {"longest_gap_s": r4(max(g)), "gaps_over_lost_after_s": sum(1 for x in g if x > GAP_S),
            "fix_rate_hz": r4(len(fixes) / (t1 - t0)) if t1 > t0 else None}


def evaluate(estimates, truth, log):
    """Metrics for one drive. Pure function of the record lists and the scenario log."""
    t_alt, t0, t1 = log.get("alt_sim_time"), log.get("drive_start_sim"), log.get("drive_end_sim")
    if t0 is None or t1 is None:
        return {"reason": "the car never drove"}
    series = car_series(truth)
    at_alt = [r for r in estimates if "n" in r and r["quad_ned"][2] < -(HOVER_ALT_M - 0.5)]
    parked = [r for r in at_alt if t_alt is not None and t_alt + 1.0 <= r["sim_time"] < t0]
    drive = [r for r in at_alt if t0 <= r["sim_time"] <= t1]
    frames = [r for r in estimates if t0 <= r["sim_time"] <= t1]
    moving, stopped = [], []
    for r in drive:
        v = velocity_at(series, r["sim_time"])
        (moving if v and math.hypot(*v) > MOVING_MPS else stopped).append(r)
    speeds, offsets = [], []
    for t, c in zip(*series):
        if t0 <= t <= t1:
            v = velocity_at(series, t)
            if v:
                speeds.append(math.hypot(*v))
            offsets.append(math.hypot(c["n"], c["e"]))
    max_off = max(offsets) if offsets else 0.0
    res = {"parked_before_drive": stats(errors(parked, series)),
           "driving_all": stats(errors(drive, series)),
           "driving_moving": stats(errors(moving, series)),
           "driving_stopped": stats(errors(stopped, series)),
           "time_alignment_moving": best_shift(moving, series),
           "gaps_while_driving": dict(gaps(drive, t0, t1), frames=len(frames),
                                      fix_fraction=r4(len(drive) / len(frames)) if frames else None),
           "car_speed_mps": {"max": r4(max(speeds)) if speeds else None, "mean": r4(mean(speeds))},
           "drive_window_sim_s": r4(t1 - t0),
           "car_max_offset_from_launch_point_m": r4(max_off),
           "reference_parked_sizing_bound_1sigma_m": r4(bound_for(HOVER_ALT_M, max_off, 0.0)),
           "criteria_open": "no pass line: car motion is not in the sizing budget"}
    return res


def controls(truth, log):
    """Evaluator self-checks from truth: as-is, offset 0.2 m north, and delayed 0.1 s."""
    t0, t1 = log.get("drive_start_sim"), log.get("drive_end_sim")
    if t0 is None or t1 is None:
        return {}
    series = car_series(truth)
    ts = [t0 + 0.1 * k for k in range(int((t1 - t0) / 0.1))]

    def fixes(dn=0.0, delay=0.0):
        out = []
        for t in ts:
            c = car_at(series, t - delay)
            if c:
                out.append({"sim_time": t, "n": c["n"] + dn, "e": c["e"], "heading_rad": c["yaw_ned"],
                            "quad_ned": [0.0, 0.0, -HOVER_ALT_M]})
        return out

    pos = stats(errors(fixes(), series))
    neg = stats(errors(fixes(dn=0.2), series))
    delayed = [f for f in fixes(delay=0.1)
               if (v := velocity_at(series, f["sim_time"])) and math.hypot(*v) > MOVING_MPS]
    lag = best_shift(delayed, series)
    ok = lambda b: "PASS" if b else "FAIL"  # noqa: E731
    return {"truth_as_estimate_zero_error": ok(pos.get("n_fixes") and pos["max_horiz_err_m"] < 1e-3),
            "offset_0p2_north_reads_0p2": ok(neg.get("n_fixes") and abs(neg["mean_err_n_m"] - 0.2) < 1e-3),
            "delay_0p1_reads_0p1": ok(lag and abs(lag["best_shift_s"] - 0.1) < 0.011)}


def mission(log):
    """Did the run do what the measurement needs? Binary steps only."""
    res = {k: bool(log.get(k)) for k in ("reached_alt", "car_armed", "route_complete")}
    res["car_stayed_in_area"] = not log.get("left_area")
    res["car_mode_at_arm"] = log.get("car_mode")
    res["verdict"] = "PASS" if all(res[k] for k in ("reached_alt", "car_armed", "route_complete",
                                                       "car_stayed_in_area")) else "FAIL"
    return res
