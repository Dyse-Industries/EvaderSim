"""Post-processing evaluation of completed simulation runs against ``assets/criteria.json``."""

from __future__ import annotations

import itertools
import json
import math
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

from evader_py.goals import enu_drive
from evader_py.scenario import Scenario
from evadersim_py.paths import assets_dir
from evadersim_py.track_check import evaluate_tracking, load_track_criteria

_POST_FLAGS = ("waypoint_fail", "quad_dist_fail", "capture_fail", "stuck_fail")
_POST_STOPS = frozenset({"waypoint_proximity", "quad_distance", "adversary_capture", "rover_stuck"})


def load_evade_criteria(path: str | Path | None = None) -> dict[str, float]:
    """Load evade pass/fail thresholds from ``assets/criteria.json`` (or ``path``)."""
    cfg = assets_dir() / "criteria.json" if path is None else Path(path)
    raw = json.loads(cfg.read_text(encoding="utf-8"))
    sec = raw.get("evade", raw)
    return {
        "capture_radius_m": float(sec["capture_radius_m"]),
        "capture_hold_s": float(sec["capture_hold_s"]),
        "stuck_speed_mps": float(sec["stuck_speed_mps"]),
        "stuck_hold_s": float(sec["stuck_hold_s"]),
        "activation_move_m": float(sec.get("activation_move_m", 0.15)),
    }


def _read_evade_samples(
    path: Path, start_s: float, end_s: float, expected: Sequence[str]
) -> tuple[
    list[tuple[float, tuple[float, float], dict[str, tuple[float, float]]]], tuple[str, ...]
]:
    names = list(dict.fromkeys(expected))
    rows: list[tuple[float, tuple[float, float], dict[str, tuple[float, float]]]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        rec = json.loads(line)
        t_raw, rover = rec.get("sim_time"), rec.get("rover")
        if t_raw is None or rover is None or not (start_s <= float(t_raw) <= end_s):
            continue
        if not expected:
            names.extend(k for k in rec if k.startswith("adversary") and k not in names)
        advs = {
            k: (float(rec[k]["n"]), float(rec[k]["e"]))
            for k in names
            if isinstance(rec.get(k), dict) and "n" in rec[k]
        }
        rows.append((float(t_raw), (float(rover["n"]), float(rover["e"])), advs))
    return rows, tuple(names)


def evaluate_evasion(
    tru: str | Path,
    start_sim: float | None,
    end_sim: float | None,
    *,
    adversary_names: Sequence[str] = (),
    criteria: Mapping[str, float] | None = None,
) -> dict[str, Any]:
    """Evaluate continuous capture and stuck holds from ``truth.jsonl``."""
    c = dict(load_evade_criteria() if criteria is None else criteria)
    d_cap, tau_cap = float(c["capture_radius_m"]), float(c["capture_hold_s"])
    v_stuck, tau_stuck = float(c["stuck_speed_mps"]), float(c["stuck_hold_s"])
    act_m = float(c.get("activation_move_m", 0.15))
    base: dict[str, Any] = {
        "capture_ok": False,
        "stuck_ok": False,
        "capture_radius_m": d_cap,
        "capture_hold_s": tau_cap,
        "stuck_speed_mps": v_stuck,
        "stuck_hold_s": tau_stuck,
    }
    path = Path(tru)
    if (
        start_sim is None
        or end_sim is None
        or not (math.isfinite(start_sim) and math.isfinite(end_sim) and end_sim > start_sim)
        or not path.is_file()
    ):
        return {**base, "error": "invalid window or missing truth.jsonl"}

    rows, names = _read_evade_samples(path, float(start_sim), float(end_sim), adversary_names)
    if len(rows) < 2 or not names or any(not any(n in r[2] for r in rows) for n in names):
        return {**base, "error": "missing adversary or rover truth samples"}

    n0, e0 = rows[0][1]
    i0 = next((i for i, r in enumerate(rows) if math.hypot(r[1][0] - n0, r[1][1] - e0) >= act_m), 0)
    active = rows[i0:] if len(rows[i0:]) >= 2 and rows[-1][0] > rows[i0][0] else rows

    cap_holds = dict.fromkeys(names, 0.0)
    max_cap, max_stuck, stuck_hold, min_d = 0.0, 0.0, 0.0, math.inf
    captured_by: str | None = None
    for (t0, r0, _), (t1, r1, advs1) in itertools.pairwise(active):
        if (dt := t1 - t0) <= 0.0:
            continue
        if math.hypot(r1[0] - r0[0], r1[1] - r0[1]) / dt < v_stuck:
            stuck_hold += dt
            max_stuck = max(max_stuck, stuck_hold)
        else:
            stuck_hold = 0.0
        for name in names:
            if (ap := advs1.get(name)) is None:
                continue
            d = math.hypot(r1[0] - ap[0], r1[1] - ap[1])
            min_d = min(min_d, d)
            cap_holds[name] = (cap_holds[name] + dt) if d <= d_cap else 0.0
            max_cap = max(max_cap, cap_holds[name])
            if cap_holds[name] >= tau_cap and captured_by is None:
                captured_by = name

    return {
        **base,
        "capture_ok": captured_by is None,
        "stuck_ok": max_stuck < tau_stuck,
        "min_adversary_dist_m": round(min_d, 4) if math.isfinite(min_d) else None,
        "max_capture_hold_s": round(max_cap, 4),
        "captured_by": captured_by,
        "max_stuck_hold_s": round(max_stuck, 4),
    }


def _drive_waypoints(scenario: Scenario) -> list[tuple[float, float]] | None:
    if not any(g.get("name") == "follow" for g in scenario.goals):
        return None
    for g in scenario.goals:
        c = g.get("content") or {}
        if (
            g.get("name") == "drive_path"
            and c.get("expect") != "reject"
            and c.get("until") != "accept"
        ):
            traj = c.get("trajectory") or []
            spd = float(traj[0][2]) if traj and len(traj[0]) > 2 else float(c.get("speed_mps", 1.5))
            e, n, _, _ = enu_drive(scenario.pose, traj, spd, float(c.get("distance_m", 4.0)))
            return [(float(ni), float(ei)) for ei, ni in zip(e[1:], n[1:], strict=True)]
    return None


def evaluate_run(run_dir: str | Path, *, criteria_path: str | Path | None = None) -> dict[str, Any]:
    """Post-process ``run_dir`` against ``criteria.json`` and update ``run.json``."""
    from evadersim_py.scenario_orchestrator import run_status_code

    rdir = Path(run_dir)
    scenario = Scenario.from_json(json.loads((rdir / "scenario.json").read_text(encoding="utf-8")))
    run: dict[str, Any] = json.loads((rdir / "run.json").read_text(encoding="utf-8"))
    for k in (*_POST_FLAGS, "tracking_check", "evasion_check"):
        run.pop(k, None)
    if run.get("stopped_at") in _POST_STOPS:
        run.pop("stopped_at", None)

    ready = (
        run.get("drive_start_sim") is not None
        and run.get("drive_end_sim") is not None
        and "stopped_at" not in run
    )
    if ready and (wps := _drive_waypoints(scenario)) is not None:
        tc = load_track_criteria(criteria_path)
        fs = run.get("follow_start_sim")
        tres = evaluate_tracking(
            rdir / "truth.jsonl",
            wps,
            run["drive_start_sim"],
            run["drive_end_sim"],
            quad_start_sim=float(fs) if fs is not None else float("inf"),
            **tc,
        )
        run["tracking_check"] = tres
        if not tres["waypoint_ok"]:
            run["waypoint_fail"] = True
            run.setdefault("stopped_at", "waypoint_proximity")
        if not tres["quad_dist_ok"]:
            run["quad_dist_fail"] = True
            run.setdefault("stopped_at", "quad_distance")

    if ready and (scenario.adversaries or scenario.name == "evade"):
        names = tuple(
            str(a.get("name") or f"adversary_{i}") for i, a in enumerate(scenario.adversaries)
        )
        eres = evaluate_evasion(
            rdir / "truth.jsonl",
            run["drive_start_sim"],
            run["drive_end_sim"],
            adversary_names=names,
            criteria=load_evade_criteria(criteria_path),
        )
        run["evasion_check"] = eres
        if not eres["capture_ok"]:
            run["capture_fail"] = True
            run.setdefault("stopped_at", "adversary_capture")
        if not eres["stuck_ok"]:
            run["stuck_fail"] = True
            run.setdefault("stopped_at", "rover_stuck")

    run["status_code"] = run_status_code(run)
    if (
        run["status_code"] != 0
        and "stopped_at" not in run
        and run.get("stage") not in (None, "done")
    ):
        run["stopped_at"] = run["stage"]
    (rdir / "run.json").write_text(json.dumps(run, indent=2) + "\n", encoding="utf-8")
    return run
