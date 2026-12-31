"""Length of a rover waypoint path."""

from __future__ import annotations

import math


def path_length_m(waypoints: list[tuple[float, float]], pose: dict[str, float]) -> float:
    """Total Euclidean length of ``waypoints`` starting from ``pose``."""
    cur = (float(pose["n"]), float(pose["e"]))
    total = 0.0
    for wp in waypoints:
        total += math.hypot(wp[0] - cur[0], wp[1] - cur[1])
        cur = wp
    return total
