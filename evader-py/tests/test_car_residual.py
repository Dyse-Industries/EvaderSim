"""The car analyzer's horizon residual: truth made by the model itself gives ~0."""

from __future__ import annotations

from typing import Any

import pytest

from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model
from evader_py.estimation.defaults import rover_platform
from evader_py.host.analyzers import CAR_HORIZON_S, analyze_car

DT = 1.0 / 30.0
COMMAND = (0.0, 0.5)


def _planted_run() -> tuple[Model, list[dict[str, Any]], list[dict[str, Any]]]:
    """Truth and inputs from the model itself, rolling at speed under a held COMMAND."""
    model = Model(rover_platform("evadersim_rover").parameters(), DT, KINEMATIC, RK2)
    state = model.initial(preload=COMMAND)
    for _ in range(900):
        state = model.step(state, COMMAND)
    state = model.initial(
        preload=COMMAND,
        phi=0.3,
        v=float(state.values[3]),
        delta=float(state.values[4]),
        duty=float(state.values[5]),
    )
    truth: list[dict[str, Any]] = []
    inputs: list[dict[str, Any]] = []
    for k in range(300):
        if k % 3 == 0:
            t = round(k * DT, 9)
            truth.append({"t": t, "state": [float(v) for v in state.values[:3]]})
            inputs.append({"t": t, "command": list(COMMAND)})
        state = model.step(state, COMMAND)
    return model, inputs, truth


def test_exact_model_gives_near_zero_residual() -> None:
    """Starting from truth speed, the exact model predicts the next half second."""
    model, inputs, truth = _planted_run()
    stats = analyze_car(
        {"name": "car", "base": "planted", "params": {}}, inputs, [], truth, car_model=model
    )
    metrics = stats["metrics"]
    assert metrics["kinematic_horizon_s"] == CAR_HORIZON_S
    assert metrics["n_step_residuals"] > 50
    assert metrics["n_step_residuals"] <= metrics["n_step_available"]
    # Starting each prediction at v = 0 (the old behaviour) gives about 3 m here.
    assert metrics["kinematic_step_residual_p95_m"] == pytest.approx(0.0, abs=0.01)
