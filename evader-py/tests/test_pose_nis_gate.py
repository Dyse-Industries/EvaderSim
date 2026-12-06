"""Pose update NIS gate rejects outliers and accepts an in-model fix."""

from __future__ import annotations

import numpy as np

from evader_py.estimation import ekf
from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model, State
from evader_py.estimation.example_coefficients import example_parameters
from evader_py.estimation.measurement import beacon_pose


def _estimate() -> tuple[ekf.Estimate, np.ndarray, np.ndarray, float]:
    process = Model(example_parameters(), 0.0333333333, KINEMATIC, RK2)
    state = process.initial(preload=(0.0, 0.0), X=0.0, Y=3.0, phi=1.5708)
    std = np.zeros(process.n)
    for name, scale in zip(("X", "Y", "phi", "v"), (0.05, 0.05, 0.02, 0.5), strict=True):
        std[process.names.index(name)] = scale
    estimate = ekf.with_calibration(ekf.Estimate(state.names, state.values, np.diag(std**2)))
    cam_pos = np.array([0.0, 3.0, 20.0])
    cam_rot = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
    return estimate, cam_pos, cam_rot, 0.13


def test_correct_pose_accepts_predicted_measurement() -> None:
    """In-model optical pose updates the estimate."""
    estimate, cam_pos, cam_rot, height = _estimate()
    measured = beacon_pose(State(estimate.names, estimate.mean), cam_pos, cam_rot, height)
    updated = ekf.correct_pose(estimate, measured, cam_pos, cam_rot, height)
    assert updated is not None
    assert np.allclose(updated.mean[:2], estimate.mean[:2], atol=1e-6)


def test_correct_pose_rejects_far_outlier() -> None:
    """Far optical-frame outlier fails the NIS gate and leaves the estimate."""
    estimate, cam_pos, cam_rot, height = _estimate()
    measured = beacon_pose(State(estimate.names, estimate.mean), cam_pos, cam_rot, height)
    measured = measured.copy()
    measured[0] += 5.0  # metres in the optical frame — far outside pose R
    updated = ekf.correct_pose(estimate, measured, cam_pos, cam_rot, height)
    assert updated is None


def test_correct_pose_ungated_applies_outlier() -> None:
    """With nis_gate=None, a far outlier still updates the mean."""
    estimate, cam_pos, cam_rot, height = _estimate()
    measured = beacon_pose(State(estimate.names, estimate.mean), cam_pos, cam_rot, height).copy()
    measured[0] += 5.0
    updated = ekf.correct_pose(estimate, measured, cam_pos, cam_rot, height, nis_gate=None)
    assert updated is not None
    assert not np.allclose(updated.mean[0], estimate.mean[0], atol=0.1)
