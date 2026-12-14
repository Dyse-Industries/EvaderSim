"""Rover truth helpers: path length and the latest rover state from ``truth.jsonl``."""

from __future__ import annotations

import json
import math
from pathlib import Path


def path_length_m(waypoints: list[tuple[float, float]], pose: dict[str, float]) -> float:
    """Total Euclidean length of ``waypoints`` starting from ``pose``."""
    cur = (float(pose["n"]), float(pose["e"]))
    total = 0.0
    for wp in waypoints:
        total += math.hypot(wp[0] - cur[0], wp[1] - cur[1])
        cur = wp
    return total


def rover_state(tru: str) -> tuple[float, float, float, float, float] | None:
    """Return latest ``(sim_time, n, e, yaw_ned, speed_mps)`` from ``truth.jsonl``."""
    p = Path(tru)
    if not p.is_file():
        return None
    lines = p.read_text(encoding="utf-8", errors="replace").splitlines()
    pts: list[tuple[float, float, float, float]] = []
    for line in reversed(lines[-20:]):
        if not line.strip():
            continue
        try:
            rec = json.loads(line)
        except json.JSONDecodeError:
            continue
        r = rec.get("rover")
        if r is not None:
            pts.append((float(rec["sim_time"]), float(r["n"]), float(r["e"]), float(r["yaw_ned"])))
            if len(pts) >= 2:
                break
    if not pts:
        return None
    t1, n1, e1, yaw1 = pts[0]
    speed = 0.0
    if len(pts) >= 2:
        t0, n0, e0, _ = pts[1]
        dt = t1 - t0
        if dt > 1e-4:
            speed = math.hypot(n1 - n0, e1 - e0) / dt
    return t1, n1, e1, yaw1, speed
