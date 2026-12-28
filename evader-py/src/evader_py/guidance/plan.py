"""Planner settings and trajectory plans."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, fields

import numpy as np

from evader_py.vehicles.rover import ISTEER, IV, IX, IY, MAX_TAN_STEER_RAD, Rover, RoverParams
from evader_py.vehicles.rover_dynamics import _rk4_step


@dataclass(frozen=True)
class IlqrConfig:
    """Cost weights, solver limits, and tracker thresholds for ``RoverPlanner`` / ``PlanTracker``."""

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
    local_replan_pos_m: float = 0.35
    local_replan_yaw_rad: float = 0.3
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
            "local_replan_pos_m",
            "local_replan_yaw_rad",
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


@dataclass(frozen=True)
class TrajectoryPlan:
    """Optimized rover trajectory, stick controls, local TVLQR gains, and segment metadata."""

    dt: float
    states: np.ndarray
    controls: np.ndarray
    gains: np.ndarray
    params: RoverParams
    cost: float
    iterations: int
    waypoints: tuple[tuple[int, float, float], ...] = ()
    segments: tuple[tuple[int, int, float], ...] = ()

    @property
    def times(self) -> np.ndarray:
        """Time vector ``[0, dt, ..., N*dt]``."""
        return np.arange(len(self.states), dtype=float) * self.dt

    def cmd_vel_schedule(self) -> np.ndarray:
        """Body-frame ``[vx_mps, yaw_rate_rad_s]`` along the trajectory."""
        vx = self.states[:, IV]
        steer = np.clip(self.states[:, ISTEER], -MAX_TAN_STEER_RAD, MAX_TAN_STEER_RAD)
        return np.column_stack((vx, vx * np.tan(steer) / self.params.wheelbase_m))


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


def resolve_cruise_speed(speed_mps: float | None, params: RoverParams) -> float:
    """Validate optional cruise speed cap (None or 0 -> ``params.top_speed_mps``)."""
    if speed_mps is None:
        return float(params.top_speed_mps)
    spd = float(speed_mps)
    if not math.isfinite(spd) or spd < 0.0:
        raise ValueError("speed_mps must be finite and non-negative")
    if spd == 0.0:
        return float(params.top_speed_mps)
    return min(spd, float(params.top_speed_mps))


def _direction_segments(states: np.ndarray) -> list[tuple[int, int, float]]:
    """Fallback segmentation splitting ``states`` into forward (+1) / reverse (-1) intervals."""
    n = len(states)
    if n < 2:
        return [(0, max(0, n - 1), 1.0)]
    vels = states[:, IV]
    signs = np.where(vels < -0.05, -1.0, np.where(vels > 0.05, 1.0, 0.0))
    nz = np.flatnonzero(signs != 0.0)
    last = float(signs[nz[0]]) if len(nz) > 0 else 1.0
    for i in range(n):
        if signs[i] != 0.0:
            last = float(signs[i])
        else:
            signs[i] = last
    segs: list[tuple[int, int, float]] = []
    start = 0
    for i in range(1, n):
        if signs[i] != signs[start]:
            segs.append((start, i - 1, float(signs[start])))
            start = i
    segs.append((start, n - 1, float(signs[start])))
    return segs


def _plan_segments(plan: TrajectoryPlan) -> list[tuple[int, int, float]]:
    """Return explicit gear segments from ``plan`` if present, else velocity-inferred segments."""
    if plan.segments:
        return [(int(s[0]), int(s[1]), float(s[2])) for s in plan.segments]
    return _direction_segments(plan.states)


def _sample_plan_state(
    rover: Rover,
    plan: TrajectoryPlan,
    cursor: float,
    *,
    seg_end: int | None = None,
) -> np.ndarray:
    """Sample ``plan`` at fractional step ``cursor`` along the exact ZOH RK4 trajectory."""
    n_ctrl = len(plan.controls)
    last_st = len(plan.states) - 1 if seg_end is None else min(int(seg_end), len(plan.states) - 1)
    c = max(0.0, min(float(cursor), float(last_st)))
    k = int(c)
    frac = c - k
    if k >= n_ctrl or k >= last_st or frac <= 1e-9:
        return plan.states[min(k, last_st)].copy()
    return _rk4_step(rover, plan.states[k], plan.controls[k], frac * plan.dt)


def _sample_plan_gain(
    plan: TrajectoryPlan,
    cursor: float,
    *,
    seg_start: int = 0,
    seg_end: int | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Return ``(ref_u, K)`` from ``plan`` clamped within the active segment's control indices."""
    m = len(plan.controls)
    hi = m - 1 if seg_end is None else max(int(seg_start), min(int(seg_end) - 1, m - 1))
    lo = max(0, min(int(seg_start), hi))
    j = int(max(float(lo), min(float(cursor), float(hi))))
    return plan.controls[j].copy(), plan.gains[j].copy()


def _project_cursor(
    states: np.ndarray,
    px: float,
    py: float,
    i0: int,
    i1: int,
    min_cursor: float,
) -> float:
    """Project ``(px, py)`` onto the polyline ``states[i0 : i1 + 1]`` returning fractional cursor."""
    dists = np.hypot(states[i0 : i1 + 1, IX] - px, states[i0 : i1 + 1, IY] - py)
    best_i = i0 + int(np.argmin(dists))
    best_c = float(best_i)
    best_d2 = float(dists[best_i - i0] ** 2)
    for m in (best_i - 1, best_i):
        if m < i0 or m >= i1:
            continue
        vx = float(states[m + 1, IX] - states[m, IX])
        vy = float(states[m + 1, IY] - states[m, IY])
        len2 = vx * vx + vy * vy
        if len2 <= 1e-12:
            continue
        t = max(
            0.0,
            min(1.0, ((px - float(states[m, IX])) * vx + (py - float(states[m, IY])) * vy) / len2),
        )
        qx = float(states[m, IX]) + t * vx
        qy = float(states[m, IY]) + t * vy
        d2 = (px - qx) ** 2 + (py - qy) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_c = float(m) + t
    return max(min_cursor, best_c)
