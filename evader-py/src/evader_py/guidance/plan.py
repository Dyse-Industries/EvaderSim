"""Planner settings and trajectory plans."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, fields

import numpy as np

from evader_py.guidance.planning_model import PX, PY, PlanningModel


@dataclass(frozen=True)
class IlqrConfig:
    """Cost weights, solver limits, and tracker thresholds for the global planner, the iLQR and ``PathTracker``."""

    # Planner discretization & stall timeout
    dt: float = 0.1
    global_spacing_m: float = 0.5
    progress_timeout_s: float = 30.0

    # Local tracking costs (world-velocity vector + position; yaw defaults to 0 for slip freedom)
    track_q_pos: float = 10.0
    track_q_yaw: float = 0.0
    track_q_v: float = 1.0
    track_r_steer: float = 0.1
    track_r_throttle: float = 0.05
    track_q_term_pos: float = 30.0
    track_q_term_yaw: float = 0.0
    track_q_term_v: float = 2.0

    # Tracker horizons and orthogonal progress / drift replan thresholds
    arrival_radius_m: float = 0.75
    search_window: int = 25
    horizon_steps: int = 20
    replan_stride: int = 5
    local_max_iterations: int = 8
    global_replan_pos_m: float = 1.5
    global_replan_cooldown_steps: int = 15
    replan_max_pos_std_m: float = 0.5
    replan_max_yaw_std_rad: float = 0.35

    def __post_init__(self) -> None:
        """Validate that all weights, limits, and thresholds are finite and in range."""
        pos_floats = (
            "dt",
            "global_spacing_m",
            "progress_timeout_s",
            "track_r_steer",
            "track_r_throttle",
            "arrival_radius_m",
        )
        nonneg_floats = (
            "track_q_pos",
            "track_q_yaw",
            "track_q_v",
            "track_q_term_pos",
            "track_q_term_yaw",
            "track_q_term_v",
            "global_replan_pos_m",
            "replan_max_pos_std_m",
            "replan_max_yaw_std_rad",
        )
        pos_ints = (
            "search_window",
            "horizon_steps",
            "replan_stride",
            "local_max_iterations",
        )
        for name in pos_floats:
            val = float(getattr(self, name))
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f"ilqr.{name} must be finite and positive")
        for name in nonneg_floats:
            val = float(getattr(self, name))
            if not math.isfinite(val) or val < 0.0:
                raise ValueError(f"ilqr.{name} must be finite and non-negative")
        for name in pos_ints:
            if int(getattr(self, name)) < 1:
                raise ValueError(f"ilqr.{name} must be >= 1")
        if int(self.global_replan_cooldown_steps) < 0:
            raise ValueError("ilqr.global_replan_cooldown_steps must be >= 0")

    def as_dict(self) -> dict[str, float | int]:
        """Return parameter name -> value mapping for ROS parameter declaration."""
        return {f.name: getattr(self, f.name) for f in fields(self)}


def validate_waypoints(xs: Sequence[float], ys: Sequence[float]) -> tuple[tuple[float, float], ...]:
    """Validate non-empty equal-length finite ``(x, y)`` waypoints, collapsing adjacent duplicates."""
    if len(xs) != len(ys) or len(xs) < 1:
        raise ValueError("waypoints x and y must be non-empty and equal length")
    out: list[tuple[float, float]] = []
    for xi, yi in zip(xs, ys, strict=True):
        xf, yf = float(xi), float(yi)
        if not (math.isfinite(xf) and math.isfinite(yf)):
            raise ValueError("waypoints must be finite")
        if not out or math.hypot(xf - out[-1][0], yf - out[-1][1]) > 1e-4:
            out.append((xf, yf))
    return tuple(out)


def resolve_cruise_speed(speed_mps: float | None, model: PlanningModel) -> float:
    """Validate optional cruise speed cap (None or 0 -> ``model.top_speed_mps``)."""
    if speed_mps is None:
        return float(model.top_speed_mps)
    spd = float(speed_mps)
    if not math.isfinite(spd) or spd < 0.0:
        raise ValueError("speed_mps must be finite and non-negative")
    if spd == 0.0:
        return float(model.top_speed_mps)
    return min(spd, float(model.top_speed_mps))


def _project_cursor(
    states: np.ndarray,
    px: float,
    py: float,
    i0: int,
    i1: int,
    min_cursor: float,
) -> float:
    """Project ``(px, py)`` onto the polyline ``states[i0 : i1 + 1]`` returning fractional cursor."""
    dists = np.hypot(states[i0 : i1 + 1, PX] - px, states[i0 : i1 + 1, PY] - py)
    best_i = i0 + int(np.argmin(dists))
    best_c = float(best_i)
    best_d2 = float(dists[best_i - i0] ** 2)
    for m in (best_i - 1, best_i):
        if m < i0 or m >= i1:
            continue
        vx = float(states[m + 1, PX] - states[m, PX])
        vy = float(states[m + 1, PY] - states[m, PY])
        len2 = vx * vx + vy * vy
        if len2 <= 1e-12:
            continue
        t = max(
            0.0,
            min(1.0, ((px - float(states[m, PX])) * vx + (py - float(states[m, PY])) * vy) / len2),
        )
        qx = float(states[m, PX]) + t * vx
        qy = float(states[m, PY]) + t * vy
        d2 = (px - qx) ** 2 + (py - qy) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_c = float(m) + t
    return max(min_cursor, best_c)
