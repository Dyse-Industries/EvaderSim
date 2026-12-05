#!/usr/bin/env python
"""Tracking statistics for the quad position loop.

The error is the viewing setpoint minus the plant position, joined after the
controller has run. Nothing in this module is fed back to the controller.
RMS, median, and the final sample are reported. No meter bound is set.

``toward`` is the sign of the command along that error. The negative control
negates the velocity command, and the sign flips. ``linear_axis`` is one axis
of ``evader_py.host.plant.quad.Plant`` driven by a capped proportional command, velocity
updated before position. ``closed_loop`` is the natural frequency and damping
of that axis with the cap idle. Both describe the model. Neither selects a gain.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np

_IDLE = 1e-9


def toward(command: np.ndarray, error: np.ndarray) -> int:
    """1 when ``command`` has a component along ``error``, -1 when against it, 0 when either is idle.

    ``error`` is setpoint minus position, the direction a proportional law commands.
    """
    direction = np.asarray(command, dtype=float).reshape(-1)
    miss = np.asarray(error, dtype=float).reshape(-1)
    if float(np.linalg.norm(direction)) <= _IDLE or float(np.linalg.norm(miss)) <= _IDLE:
        return 0
    return 1 if float(direction @ miss) > 0.0 else -1


def linear_axis(
    position: float,
    velocity: float,
    setpoint: float,
    kp: float,
    tau: float,
    dt: float,
    v_cap: float,
) -> tuple[float, float, float]:
    """One plant step on one axis with a capped proportional velocity command.

    The command is ``kp * (setpoint - position)``, held to ``±v_cap``. Velocity
    takes that command through the lag ``tau``, then position integrates the
    new velocity. This is the update in ``evader_py.host.plant.quad.Plant.step``.
    """
    if tau <= 0.0 or dt <= 0.0:
        raise ValueError("tau and dt must be positive")
    v_cmd = kp * (setpoint - position)
    if abs(v_cmd) > v_cap:
        v_cmd = math.copysign(v_cap, v_cmd)
    velocity = velocity + dt * (v_cmd - velocity) / tau
    position = position + dt * velocity
    return position, velocity, v_cmd


def closed_loop(kp: float, tau: float) -> dict[str, float | str]:
    """Natural frequency and damping of the unsaturated proportional loop on one axis.

    The axis is ``tau * p'' + p' + kp * p = kp * setpoint``. ``wn`` is
    ``sqrt(kp / tau)`` and ``zeta`` is ``1 / (2 * sqrt(kp * tau))``. The two
    numbers are derived from the gain and the plant lag passed in. They are
    not a tuning result, and they do not apply once a speed cap holds the command.
    """
    if kp <= 0.0 or tau <= 0.0:
        raise ValueError("kp and tau must be positive")
    return {
        "wn_rad_s": math.sqrt(kp / tau),
        "zeta": 1.0 / (2.0 * math.sqrt(kp * tau)),
        "kp": kp,
        "tau_s": tau,
        "applies_to": "unsaturated proportional loop on one axis",
    }


def summarize(joined: Sequence[Sequence[dict]]) -> dict:
    """RMS, median, toward-setpoint fraction, cap fraction, and residual over seeds.

    Each row carries ``plant_error`` (setpoint minus plant, metres),
    ``residual`` (plant minus the shadow plant, metres), ``toward_horizontal``,
    ``toward_vertical``, ``speed_capped``, ``vertical_capped``, and
    ``tilt_capped``. The result is unscored.
    """
    if not joined or not joined[0]:
        raise ValueError("no steps")
    steps = min(len(rows) for rows in joined)
    err = np.array([[row["plant_error"] for row in rows[:steps]] for rows in joined], dtype=float)
    residual = np.array([[row["residual"] for row in rows[:steps]] for rows in joined], dtype=float)
    horiz = np.hypot(err[:, :, 0], err[:, :, 1])
    toward_h = np.array(
        [[row["toward_horizontal"] for row in rows[:steps]] for rows in joined], dtype=float
    )
    toward_v = np.array(
        [[row["toward_vertical"] for row in rows[:steps]] for rows in joined], dtype=float
    )
    speed = np.array(
        [[row["speed_capped"] for row in rows[:steps]] for rows in joined], dtype=float
    )
    vertical = np.array(
        [[row["vertical_capped"] for row in rows[:steps]] for rows in joined], dtype=float
    )
    tilt = np.array([[row["tilt_capped"] for row in rows[:steps]] for rows in joined], dtype=float)
    return {
        "verdict": None,
        "note": "Statistics on the host plant. Unscored. No threshold is set.",
        "runs": len(joined),
        "steps": steps,
        "t": [row["t"] for row in joined[0][:steps]],
        "horizontal_error_rms_m": _rms(horiz),
        "horizontal_error_median_m": float(np.median(horiz)),
        "horizontal_error_final_m": float(horiz[:, -1].mean()),
        "horizontal_error_m": horiz.mean(axis=0).tolist(),
        "vertical_error_rms_m": _rms(err[:, :, 2]),
        "vertical_error_median_m": float(np.median(np.abs(err[:, :, 2]))),
        "vertical_error_final_m": float(np.abs(err[:, -1, 2]).mean()),
        "toward_horizontal": _toward_fraction(toward_h),
        "toward_vertical": _toward_fraction(toward_v),
        "residual_rms_m": _rms(np.linalg.norm(residual, axis=2)),
        "speed_cap_fraction": float(speed.mean()),
        "vertical_cap_fraction": float(vertical.mean()),
        "tilt_cap_fraction": float(tilt.mean()),
    }


def _rms(values: np.ndarray) -> float:
    """Root mean square of every entry."""
    return float(np.sqrt(np.mean(np.asarray(values, dtype=float) ** 2)))


def _toward_fraction(flags: np.ndarray) -> float | None:
    """Fraction of active samples that point toward the setpoint. None when every sample is idle."""
    active = np.asarray(flags, dtype=float).reshape(-1)
    active = active[active != 0.0]
    if active.size == 0:
        return None
    return float(np.mean(active > 0.0))
