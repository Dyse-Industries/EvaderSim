"""Tests that terrain rover and terrain parameters reject impossible values."""

from __future__ import annotations

import json
from collections.abc import Callable

import numpy as np
import pytest
from pydantic import ValidationError

from evader_py.estimation.description import (
    DEFAULT_ROVER_MODEL,
    HEAVY_ROVER_MODEL,
    PARAMS_DIR,
)
from evader_py.terrain import load_terrain_params
from evader_py.vehicles.terrain_rover import (
    ChassisParams,
    DrivetrainParams,
    SamplerParams,
    SteeringParams,
    SuspensionParams,
    TerrainRover,
    TireParams,
    rover_dynamics,
)


@pytest.mark.parametrize(
    ("build", "match"),
    [
        (lambda: ChassisParams(mass_kg=float("nan")), "finite number"),
        (lambda: ChassisParams(mass=9.0), "Extra inputs"),
        (lambda: ChassisParams().model_copy(update={"mass": 9.0}), "Extra inputs"),
        (lambda: ChassisParams().model_copy(update={"mass_kg": -1.0}), "greater than 0"),
        (lambda: ChassisParams(inertia_diag=(0.01, 0.01, 0.11)), "no rigid body"),
        (lambda: ChassisParams(steering=SteeringParams(gain=4.0)), "inner wheel"),
        (lambda: ChassisParams(mass_kg=40.0), "fully compressed"),
        (lambda: ChassisParams(mass_kg=0.5), "hubs outweigh"),
        (lambda: ChassisParams(tires=(TireParams(),) * 3), "Field required"),
        (lambda: DrivetrainParams(torque_split=(0.5, 0.5, 0.5, 0.5)), "sum to 1"),
        (lambda: SteeringParams(delta_min_rad=-0.3), "must equal -delta_max_rad"),
        (lambda: SamplerParams(n_theta=1), "greater than or equal to 2"),
        (
            lambda: load_terrain_params("flat").model_copy(update={"pacejka_C": 2.5}),
            "less than or equal to 2",
        ),
        (
            lambda: load_terrain_params("flat").model_copy(update={"heightfield_kind": "x"}),
            "'flat', 'sinusoid' or 'slope'",
        ),
    ],
)
def test_impossible_parameters_are_rejected(build: Callable[[], object], match: str) -> None:
    """Each impossible value, unknown field or inconsistent set fails for its own reason."""
    with pytest.raises(ValidationError, match=match):
        build()


def test_model_copy_rebuilds_cached_arrays() -> None:
    """A copy uses its updated springs after the original has cached its array."""
    chassis = ChassisParams()
    np.testing.assert_allclose(chassis.k_s, 800.0)
    stiff = chassis.model_copy(update={"suspensions": (SuspensionParams(k_s=1600.0),) * 4})
    np.testing.assert_allclose(stiff.k_s, 1600.0)


@pytest.mark.parametrize("robot", [DEFAULT_ROVER_MODEL, HEAVY_ROVER_MODEL])
def test_robot_file_states_every_parameter(robot: str) -> None:
    """A field missing from a robot's file would silently take the Python default."""
    chassis = ChassisParams.from_robot(robot)
    text = (PARAMS_DIR / f"{robot}.json").read_text(encoding="utf-8")
    assert json.loads(text) == chassis.model_dump(mode="json")


@pytest.mark.parametrize("robot", [DEFAULT_ROVER_MODEL, HEAVY_ROVER_MODEL])
def test_resting_tires_carry_the_vehicle_weight_once(robot: str) -> None:
    """``mass_kg`` already includes the hubs, so they must not load the tires a second time."""
    rover = TerrainRover(robot, "flat")
    rest = rover.at_rest(settle_s=1.0)
    _, aux = rover_dynamics(rest, np.zeros(2), rover.surface, rover.chassis, return_aux=True)
    weight = rover.chassis.mass_kg * rover.chassis.gravity
    assert aux["fz_contact"].sum() == pytest.approx(weight, rel=0.02)


def test_terrain_rover_loads_the_named_rover_and_terrain() -> None:
    """Two names select the rover file and the terrain file."""
    rover = TerrainRover("rover_heavy", "hills")
    assert rover.chassis == ChassisParams.from_robot("rover_heavy")
    assert rover.surface.params == load_terrain_params("hills")
