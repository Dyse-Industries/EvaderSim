"""Truth-based tracking checks: rover waypoint proximity/order and quad horizontal distance."""

from __future__ import annotations

import itertools
import json
import math
from collections.abc import Sequence
from pathlib import Path
from typing import Any

from evadersim_py.paths import assets_dir

WAYPOINT_RADIUS_M = 1.0
QUAD_MAX_HORIZ_M = 2.0


def load_track_criteria(path: str | Path | None = None) -> dict[str, float]:
    """Load track pass/fail thresholds from ``assets/criteria.json`` (or ``path``)."""
    cfg = assets_dir() / "criteria.json" if path is None else Path(path)
    raw = json.loads(cfg.read_text(encoding="utf-8"))
    sec = raw.get("track", raw)
    return {
        "waypoint_radius_m": float(sec["waypoint_radius_m"]),
        "quad_max_horiz_m": float(sec["quad_max_horiz_m"]),
    }


def _read_window(
    path: Path, start_sim: float, end_sim: float, quad_start_sim: float
) -> tuple[list[tuple[float, float]], list[tuple[float, float]]]:
    """Read rover positions in ``[start_sim, end_sim]`` and quad distances from ``quad_start_sim``."""
    rover: list[tuple[float, float]] = []
    quad_dists: list[tuple[float, float]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        try:
            rec = json.loads(line)
        except json.JSONDecodeError:
            continue
        t_raw = rec.get("sim_time")
        if t_raw is None or rec.get("rover") is None:
            continue
        t = float(t_raw)
        if not (start_sim <= t <= end_sim):
            continue
        rn, re = float(rec["rover"]["n"]), float(rec["rover"]["e"])
        rover.append((rn, re))
        if t >= quad_start_sim and rec.get("quad") is not None:
            qn, qe = float(rec["quad"]["n"]), float(rec["quad"]["e"])
            quad_dists.append((math.hypot(qn - rn, qe - re), t))
    return rover, quad_dists


def _match_waypoints(
    rover: Sequence[tuple[float, float]],
    waypoints_ne: Sequence[tuple[float, float]],
    radius_m: float,
) -> tuple[list[int], list[float], list[int], bool]:
    """Match waypoints sequentially along ``rover`` so repeated waypoints stay ordered."""
    indices: list[int] = []
    dists: list[float] = []
    missed: list[int] = []
    cursor = 0
    for wp_idx, (wn, we) in enumerate(waypoints_ne):
        wp_dists = [math.hypot(rn - wn, re - we) for rn, re in rover]
        hit = next((i for i in range(cursor, len(wp_dists)) if wp_dists[i] <= radius_m), None)
        if hit is not None:
            best_i = hit
            best_d = wp_dists[hit]
            j = hit + 1
            while j < len(wp_dists) and wp_dists[j] <= radius_m:
                if wp_dists[j] < best_d:
                    best_d, best_i = wp_dists[j], j
                j += 1
            indices.append(best_i)
            dists.append(best_d)
            cursor = best_i
            continue
        earlier = [(wp_dists[i], i) for i in range(cursor) if wp_dists[i] <= radius_m]
        if earlier:
            best_d, best_i = min(earlier, key=lambda x: x[0])
        else:
            best_d, best_i = min(((d, i) for i, d in enumerate(wp_dists)), key=lambda x: x[0])
            missed.append(wp_idx)
        indices.append(best_i)
        dists.append(best_d)
    out_of_order = any(b < a for a, b in itertools.pairwise(indices))
    return indices, dists, missed, out_of_order


def evaluate_tracking(
    tru: str | Path,
    waypoints_ne: Sequence[tuple[float, float]],
    start_sim: float | None,
    end_sim: float | None,
    *,
    quad_start_sim: float | None = None,
    waypoint_radius_m: float | None = None,
    quad_max_horiz_m: float | None = None,
) -> dict[str, Any]:
    """Check sequential rover waypoint proximity/order and quad horizontal distance."""
    defaults = (
        load_track_criteria() if (waypoint_radius_m is None or quad_max_horiz_m is None) else {}
    )
    wp_rad = float(
        defaults["waypoint_radius_m"] if waypoint_radius_m is None else waypoint_radius_m
    )
    q_max = float(defaults["quad_max_horiz_m"] if quad_max_horiz_m is None else quad_max_horiz_m)
    base: dict[str, Any] = {
        "waypoint_ok": False,
        "quad_dist_ok": False,
        "waypoint_radius_m": wp_rad,
        "quad_max_horiz_m": q_max,
    }
    path = Path(tru)
    if (
        start_sim is None
        or end_sim is None
        or not (math.isfinite(start_sim) and math.isfinite(end_sim) and end_sim >= start_sim)
    ):
        return {**base, "error": "invalid drive sim time window"}
    if not path.is_file() or not waypoints_ne:
        return {**base, "error": "missing truth.jsonl or waypoints"}

    q_start = (
        float(start_sim) if quad_start_sim is None else max(float(start_sim), float(quad_start_sim))
    )
    rover, quad_dists = _read_window(path, float(start_sim), float(end_sim), q_start)
    if not rover:
        return {**base, "error": "insufficient truth samples in drive window"}

    indices, dists, missed, out_of_order = _match_waypoints(rover, waypoints_ne, wp_rad)
    result: dict[str, Any] = {
        **base,
        "waypoint_ok": not missed and not out_of_order,
        "waypoints_missed": missed,
        "waypoints_out_of_order": out_of_order,
        "closest_indices": indices,
        "worst_waypoint_dist_m": round(max(dists), 4),
    }
    if not quad_dists:
        return {**result, "quad_error": "no quad truth samples in follow window"}
    max_quad, max_quad_t = max(quad_dists, key=lambda x: x[0])
    return {
        **result,
        "quad_dist_ok": max_quad <= q_max,
        "max_quad_rover_horiz_m": round(max_quad, 4),
        "max_quad_rover_horiz_sim_time": round(max_quad_t, 4),
    }
