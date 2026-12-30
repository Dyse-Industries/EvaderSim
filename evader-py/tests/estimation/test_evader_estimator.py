"""Unit tests for EvaderEstimator, VelocityBody, and EvaderTracker."""

from __future__ import annotations

import math

import numpy as np

from evader_py.estimation.evader_estimator import (
    IVX,
    IVY,
    IWZ,
    IX,
    IY,
    IYAW,
    IZ,
    VELOCITY_BODY_NX,
    EvaderEstimator,
    Pose6Measurement,
    TerrainSurface,
    VelocityBody,
    VelocityBodyParams,
)
from evader_py.estimation.evader_tracker import EvaderTracker, TrackerConfig, TrackState


class _RampSurface:
    """Simple sloped plane z = 0.2 * x - 0.1 * y matching TerrainSurface."""

    def height_fn(self, x: float | np.ndarray, y: float | np.ndarray) -> float | np.ndarray:
        return 0.2 * x - 0.1 * y


def _make_estimator(surface: TerrainSurface | None = None) -> EvaderEstimator:
    model = VelocityBody(VelocityBodyParams(), surface=surface)
    Q = np.diag([0.05, 0.05, 0.03, 0.03, 0.03, 0.08, 0.35, 0.35, 0.15]) ** 2
    P0 = np.diag([0.25, 0.25, 0.25, 0.10, 0.10, 0.20, 0.50, 0.50, 0.20]) ** 2
    return EvaderEstimator(model, Q, P0)


def test_velocity_body_predict_flat() -> None:
    """Flat-ground prediction advances pose and velocity with symmetric covariance."""
    est = _make_estimator()
    est.reset(np.zeros(VELOCITY_BODY_NX))
    u = np.array([1.0, 0.5, 0.2], dtype=float)
    for _ in range(20):
        est.predict(u, 0.05)

    assert est.x is not None and est.P is not None
    assert est.x[IX] > 0.5
    assert est.x[IY] > 0.2
    assert est.x[IYAW] > 0.1
    assert est.x[IVX] > 0.9
    assert est.x[IVY] > 0.4
    assert est.x[IWZ] > 0.15
    assert np.allclose(est.P, est.P.T)


def test_velocity_body_projects_onto_surface() -> None:
    """Prediction projects the body z coordinate onto the terrain surface."""
    surface = _RampSurface()
    est = _make_estimator(surface=surface)
    est.reset(np.zeros(VELOCITY_BODY_NX))
    u = np.array([1.0, 0.0, 0.0], dtype=float)
    for _ in range(20):
        est.predict(u, 0.05)

    assert est.x is not None
    expected_z = surface.height_fn(est.x[IX], est.x[IY])
    assert math.isclose(est.x[IZ], expected_z, abs_tol=1e-9)


def test_pose6_update_and_nis_gate() -> None:
    """Inlier pose updates are accepted while outliers are rejected by the NIS gate."""
    est = _make_estimator()
    est.reset(np.zeros(VELOCITY_BODY_NX))
    R = np.diag([0.1, 0.1, 0.1, 0.1, 0.1, 0.1]) ** 2

    meas = Pose6Measurement(np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]), R, nis_gate=16.81)
    nis, accepted, _ = est.update(meas)
    assert accepted
    assert nis >= 0.0
    assert est.x is not None and est.x[IX] > 0.0

    outlier = Pose6Measurement(np.array([10.0, 10.0, 0.0, 0.0, 0.0, 0.0]), R, nis_gate=16.81)
    x_before = est.x.copy()
    nis_out, accepted_out, _ = est.update(outlier)
    assert not accepted_out
    assert nis_out > 16.81
    assert np.allclose(est.x, x_before)


def test_tracker_state_machine_and_rewind() -> None:
    """Tracker transitions through acquiring, locked, and rewind updates."""
    est = _make_estimator()
    cfg = TrackerConfig(history_s=1.0, locked_hold_s=0.3, lost_after_s=0.6, rejects_to_reset=2)
    tracker = EvaderTracker(est, cfg)
    R = np.diag([0.1, 0.1, 0.1, 0.1, 0.1, 0.1]) ** 2

    assert tracker.status(0) == TrackState.ACQUIRING

    t0 = 1_000_000_000
    pose0 = np.zeros(6)
    res0 = tracker.update(t0, Pose6Measurement(pose0, R, nis_gate=16.81), reset_pose6=pose0)
    assert res0.reset and res0.accepted
    assert tracker.status(t0) == TrackState.LOCKED

    u = np.array([1.0, 0.0, 0.0])
    tracker.predict(t0 + 100_000_000, u)
    tracker.predict(t0 + 200_000_000, u)

    # Late in-order measurement at t0 + 100ms triggers rewind + re-predict.
    x_pred = est.x.copy()
    late_pose = np.array([0.08, 0.0, 0.0, 0.0, 0.0, 0.0])
    res_late = tracker.update(t0 + 100_000_000, Pose6Measurement(late_pose, R, nis_gate=16.81))
    assert res_late.applied and res_late.accepted and not res_late.reset
    assert est.x is not None and not np.allclose(est.x, x_pred)

    assert tracker.status(t0 + 450_000_000) == TrackState.COASTING
    assert tracker.status(t0 + 800_000_000) == TrackState.LOST
