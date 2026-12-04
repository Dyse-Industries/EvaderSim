"""Simulated quad plant on example coefficients (evader_py.quad). Not a fit to any quad."""

import math

import numpy as np

from evader_py.quad import GRAVITY, Plant, QuadParameters, tilt_rad

P = QuadParameters(tau_s=0.5)


def test_velocity_lag() -> None:
    """Velocity is 1 - exp(-1) after one time constant."""
    plant = Plant(P, (0.0, 0.0, 15.0))
    dt = 0.001
    for _ in range(round(P.tau_s / dt)):
        plant.step((1.0, 0.0, 0.0), 0.0, dt)
    assert abs(plant.state.velocity[0] - (1.0 - math.exp(-1.0))) <= 2e-3, "velocity after one tau"


def test_tilt_follows_acceleration_and_is_capped() -> None:
    """Tilt is atan(a/g) and stops at the tilt cap."""
    plant = Plant(P, (0.0, 0.0, 15.0))
    plant.state.accel = np.array([2.0, 0.0, 0.0])
    assert abs(tilt_rad(plant.plant_pose()) - math.atan(2.0 / GRAVITY)) <= 1e-9, (
        "tilt is not atan(a/g)"
    )
    assert plant.plant_pose().rotation[0, 2] > 0.0, "body up should lean toward the acceleration"
    plant.state.accel = np.array([50.0, 0.0, 0.0])
    assert abs(tilt_rad(plant.plant_pose()) - P.max_tilt_rad) <= 1e-9, "tilt cap"


def test_reported_pose_without_navigation_error() -> None:
    """Zero navigation error leaves the reported pose equal to the plant pose."""
    plant = Plant(P, (0.0, 0.0, 15.0))
    plant.state.accel = np.array([2.0, 0.0, 0.0])
    reported, true = plant.reported_pose(), plant.plant_pose()
    assert np.allclose(reported.position, true.position)
    assert np.allclose(reported.rotation, true.rotation), (
        "zero navigation error changed the reported pose"
    )


def test_level_hover_is_identity() -> None:
    """Level hover at zero yaw is the identity rotation."""
    level = Plant(P, (0.0, 0.0, 15.0), yaw=0.0)
    assert np.allclose(level.plant_pose().rotation, np.eye(3))
