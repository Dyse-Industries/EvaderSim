"""Global plan: evenly spaced points on the straight legs between waypoints."""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np

from evader_py.guidance.plan import TrajectoryPlan
from evader_py.vehicles.rover import IV, IV_LAG, IX, IY, IYAW, NU, NX, RoverParams, wrap_pi


def upsample_waypoints(
    x0: np.ndarray,
    waypoints: Sequence[tuple[float, float, float]],
    params: RoverParams,
    spacing_m: float,
) -> TrajectoryPlan:
    """Drop points about ``spacing_m`` apart from ``x0`` through every ``(x, y, v)`` waypoint.

    The spacing is rounded so each waypoint is a point. Legs slower than the fastest leg get
    proportionally closer points, because the plan has one time step. The points ignore the
    rover's turning limits; the local plan smooths them.
    """
    paces = [min(v, params.top_speed_mps) for _, _, v in waypoints]
    dt = spacing_m / max(paces)
    px, py, yaw = float(x0[IX]), float(x0[IY]), float(x0[IYAW])
    sign = 1.0
    states: list[np.ndarray] = []
    marks: list[tuple[int, float, float, float]] = []
    for (wx, wy, _), pace in zip(waypoints, paces, strict=True):
        leg_m = math.hypot(wx - px, wy - py)
        if leg_m > 1e-6:
            course = math.atan2(wy - py, wx - px)
            # Back up the whole leg when it points more than 90 degrees off the heading.
            sign = -1.0 if math.cos(course - yaw) < -1e-9 else 1.0
            yaw = course if sign > 0.0 else float(wrap_pi(course + math.pi))
        n = max(1, round(leg_m / (pace * dt)))
        for j in range(n):
            state = np.zeros(NX)
            state[[IX, IY, IYAW]] = px + j / n * (wx - px), py + j / n * (wy - py), yaw
            state[IV] = sign * leg_m / (n * dt)
            state[IV_LAG] = state[IV] / params.top_speed_mps
            states.append(state)
        px, py = wx, wy
        marks.append((len(states), wx, wy, pace))
    end = states[-1].copy()
    end[[IX, IY]] = px, py
    controls = np.zeros((len(states), NU))
    controls[:, 1] = [state[IV_LAG] for state in states]
    return TrajectoryPlan(
        dt=dt,
        states=np.array([*states, end]),
        controls=controls,
        gains=np.zeros((len(states), NU, NX)),
        params=params,
        cost=0.0,
        iterations=0,
        waypoints=tuple(marks),
    )
