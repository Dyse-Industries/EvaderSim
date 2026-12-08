"""Sign-safe longitudinal force and the filter's speed disturbance."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest

from evader_py.estimation import ekf
from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model, Parameters, longitudinal_force
from evader_py.estimation.defaults import example_parameters


def _resisting() -> Parameters:
    return replace(example_parameters(), motor_speed_gain=2.0, rolling_resistance=4.7, drag=3.1)


def test_resistance_opposes_motion_in_both_directions_and_is_zero_at_rest() -> None:
    """Coasting decelerates forward and reverse motion alike, and nothing pushes a car at rest."""
    p = _resisting()
    assert longitudinal_force(0.0, 0.0, p) == 0.0
    for speed in (0.5, 2.0, 4.0):
        assert longitudinal_force(speed, 0.0, p) < 0.0
        assert longitudinal_force(-speed, 0.0, p) == pytest.approx(
            -longitudinal_force(speed, 0.0, p)
        )


def test_motor_speed_term_opposes_speed_in_reverse() -> None:
    """Reverse throttle while reversing is weakened by speed, not amplified (back-EMF sign)."""
    p = replace(_resisting(), rolling_resistance=0.0, drag=0.0)
    assert longitudinal_force(-3.0, -1.0, p) > longitudinal_force(-0.5, -1.0, p)
    assert longitudinal_force(3.0, 1.0, p) < longitudinal_force(0.5, 1.0, p)


def _coast(seconds: float) -> list[float]:
    process = Model(example_parameters(), 1 / 30, KINEMATIC, RK2)
    state = process.initial()
    std = np.zeros(process.n)
    std[[process.names.index(n) for n in ("X", "Y", "phi", "v")]] = (0.05, 0.05, 0.02, 0.05)
    estimate = ekf.with_calibration(ekf.Estimate(state.names, state.values, np.diag(std**2)))
    out = []
    for _ in range(round(seconds * 30)):
        estimate = ekf.predict(estimate, (0.0, 0.0), process, process_noise_std={})
        out.append(math.sqrt(estimate.covariance[0, 0] + estimate.covariance[1, 1]))
    return out


def test_speed_disturbance_grows_position_std_on_a_stopped_coast() -> None:
    """With no other process noise, a stopped car's position std still grows by about σ_d · t early on."""
    std = _coast(25.0)
    at = lambda s: std[round(s * 30) - 1]  # noqa: E731
    assert at(2.0) == pytest.approx(ekf.SPEED_DISTURBANCE_STD * 2.0, rel=0.25)
    assert at(25.0) > 3.0  # metres: a creep the camera cannot see still leaves the filter unsure
    assert at(25.0) > 2.0 * at(5.0)


def test_speed_disturbance_mean_decays_and_moves_along_heading() -> None:
    """A disturbance moves X along the heading and decays with its time constant."""
    process = Model(example_parameters(), 1 / 30, KINEMATIC, RK2)
    state = process.initial()
    estimate = ekf.with_calibration(
        ekf.Estimate(state.names, state.values, np.eye(process.n) * 1e-6)
    )
    mean = estimate.mean.copy()
    mean[estimate.index("speed_disturbance")] = 0.3
    estimate = ekf.Estimate(estimate.names, mean, estimate.covariance)
    for _ in range(30):
        estimate = ekf.predict(estimate, (0.0, 0.0), process, process_noise_std={})
    decay = math.exp(-1.0 / ekf.SPEED_DISTURBANCE_TIME_S)
    assert estimate.get("speed_disturbance") == pytest.approx(0.3 * decay, rel=1e-6)
    assert estimate.get("X") == pytest.approx(
        0.3 * ekf.SPEED_DISTURBANCE_TIME_S * (1 - decay), rel=0.02
    )
    assert abs(estimate.get("Y")) < 1e-9
