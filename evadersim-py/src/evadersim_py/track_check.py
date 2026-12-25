"""Truth-based tracking checks: rover waypoint proximity/order and quad horizontal distance."""

from __future__ import annotations

import itertools
import json
import math
from collections.abc import Sequence
from pathlib import Path
from typing import Any

WAYPOINT_RADIUS_M = 1.0
QUAD_MAX_HORIZ_M = 2.0


def _read_window(
    path: Path, start_sim: float, end_sim: float
) -> tuple[list[tuple[float, float]], list[tuple[float, float]]]:
    rover: list[tuple[float, float]] = []
    quad_dists: list[tuple[float, float]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        try:
            rec = json.loads(line)
        except json.JSONDecodeError:
            continue
        t = rec.get("sim_time")
        if t is None or not (start_sim <= float(t) <= end_sim) or rec.get("rover") is None:
            continue
        rn, re = float(rec["rover"]["n"]), float(rec["rover"]["e"])
        rover.append((rn, re))
        if rec.get("quad") is not None:
            qn, qe = float(rec["quad"]["n"]), float(rec["quad"]["e"])
            quad_dists.append((math.hypot(qn - rn, qe - re), float(t)))
    return rover, quad_dists


def evaluate_tracking(
    tru: str | Path,
    waypoints_ne: Sequence[tuple[float, float]],
    start_sim: float | None,
    end_sim: float | None,
    *,
    waypoint_radius_m: float = WAYPOINT_RADIUS_M,
    quad_max_horiz_m: float = QUAD_MAX_HORIZ_M,
) -> dict[str, Any]:
    """Check rover waypoint proximity/order and max quad-to-rover horizontal distance."""
    base: dict[str, Any] = {
        "waypoint_ok": False,
        "quad_dist_ok": False,
        "waypoint_radius_m": waypoint_radius_m,
        "quad_max_horiz_m": quad_max_horiz_m,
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

    rover, quad_dists = _read_window(path, float(start_sim), float(end_sim))
    if not rover or not quad_dists:
        return {**base, "error": "insufficient truth samples in drive window"}

    closest = [
        min(
            ((math.hypot(rn - wn, re - we), i) for i, (rn, re) in enumerate(rover)),
            key=lambda x: x[0],
        )
        for wn, we in waypoints_ne
    ]
    indices = [idx for _, idx in closest]
    dists = [d for d, _ in closest]
    missed = [i for i, d in enumerate(dists) if d > waypoint_radius_m]
    out_of_order = any(b < a for a, b in itertools.pairwise(indices))
    max_quad, max_quad_t = max(quad_dists, key=lambda x: x[0])

    return {
        **base,
        "waypoint_ok": not missed and not out_of_order,
        "quad_dist_ok": max_quad <= quad_max_horiz_m,
        "waypoints_missed": missed,
        "waypoints_out_of_order": out_of_order,
        "closest_indices": indices,
        "worst_waypoint_dist_m": round(max(dists), 4),
        "max_quad_rover_horiz_m": round(max_quad, 4),
        "max_quad_rover_horiz_sim_time": round(max_quad_t, 4),
    }
