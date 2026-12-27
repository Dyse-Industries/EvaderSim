"""Unit tests for the 8-state RoverEkf and hardened PnP solvers."""

from __future__ import annotations

import numpy as np

from evader_py.estimation.rover_ekf import (
    CorrectionFade,
    EkfNoiseParams,
    RoverEkf,
    _discrete_F,
    compute_nees,
    state_error,
)
from evader_py.perception.model import BeaconParams, CameraModel, CameraParams
from evader_py.perception.solvers import solve_beacon_pnp_camera
from evader_py.vehicles.rover import IX, IY, IYAW, NX, Rover


def test_rover_ekf_predict_and_update_pose() -> None:
    """Synthetic predict + Joseph 6DoF pose update reduces covariance and stays consistent."""
    rover = Rover()
    noise = EkfNoiseParams()
    ekf = RoverEkf(rover, noise, use_rk4=True)
    x0 = np.zeros(NX, dtype=float)
    x0[2], x0[IYAW] = 0.13, 0.1
    ekf.reset(x0)

    u = np.array([0.2, 0.5], dtype=float)
    x_true = x0.copy()
    for _ in range(10):
        x_true = rover.step(x_true, u, 0.05)
        ekf.predict(u, 0.05)

    p_before = np.trace(ekf.P[:6, :6])
    nis, accepted, innov = ekf.update_pose(x_true[:6])
    assert accepted is True
    assert nis >= 0.0
    assert innov.shape == (6,)
    assert np.trace(ekf.P[:6, :6]) < p_before
    err = state_error(ekf.x, x_true)
    assert compute_nees(err, ekf.P, (IX, IY, IYAW)) < 20.0


def test_rover_ekf_nis_gate_rejects_outlier() -> None:
    """A large pose outlier is rejected by the chi2 NIS gate without modifying state."""
    ekf = RoverEkf(use_rk4=True)
    x0 = np.zeros(NX, dtype=float)
    ekf.reset(x0)
    x_before = ekf.x.copy()
    nis, accepted, _ = ekf.update_pose(np.array([10.0, 10.0, 0.0, 0.0, 0.0, 0.0]))
    assert accepted is False
    assert nis > ekf.noise.nis_gate
    np.testing.assert_allclose(ekf.x, x_before)


def test_solve_beacon_pnp_camera_handles_extra_blob() -> None:
    """SQPnP camera-frame solver recovers pose and led_ids even with an extra FP blob."""
    beacon = BeaconParams(
        leds_beacon_m=(
            (0.02, -0.10, 0.12),
            (0.02, 0.10, 0.12),
            (0.19320508075688772, 0.0, 0.12),
            (-0.18, -0.10, 0.12),
        )
    )
    cam = CameraParams(1280, 800, 1108.5, 1108.5, 640.0, 400.0)
    model = CameraModel(cam)
    # Camera looking straight down from z=5m: optical +z is world -z
    R_wc = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=float)
    t_wc = np.array([0.0, 0.0, 5.0], dtype=float)
    uv, vis, _ = model.project(beacon.points, R_wc, t_wc)
    assert vis.all()
    # Permute LEDs and append one false-positive blob
    det_pts = np.vstack([uv[[2, 0, 3, 1]], [[50.0, 50.0]]])
    sol = solve_beacon_pnp_camera(det_pts, beacon, cam, max_reproj_px=2.0)
    assert sol is not None
    R_cr, t_cr, led_ids, err = sol
    assert err < 1.0
    assert R_cr[2, 2] < 0.0
    assert led_ids == [2, 0, 3, 1, -1]
    np.testing.assert_allclose(t_wc + R_wc @ t_cr, np.zeros(3), atol=1e-2)


def test_fast_discrete_F_matches_expm_linearize() -> None:
    """Scaling-and-squaring ``_discrete_F`` matches exact ``Rover.linearize`` at EKF step size."""
    rover = Rover()
    x = np.array([1.0, -2.0, 0.13, 0.05, -0.04, 0.7, 1.4, 0.12, 0.3], dtype=float)
    u = np.array([0.4, 0.6], dtype=float)
    F_exact, _ = rover.linearize(x, u, 0.0333333333)
    F_fast = _discrete_F(rover, x, u, 0.0333333333)
    np.testing.assert_allclose(F_fast, F_exact, rtol=1e-4, atol=1e-5)


def test_correction_fade_hides_a_step_then_decays() -> None:
    """The output starts at the old pose, decays by e per fade_s, and carries the offset in P."""
    before, after = np.zeros(NX), np.zeros(NX)
    before[IYAW], after[IX], after[IYAW] = 3.1, 2.0, -3.1
    P = np.eye(NX)
    fade = CorrectionFade(0.5)
    fade.output(before, P, 0.0)
    fade.add(before, after)
    x, P_out = fade.output(after, P, 0.0)
    np.testing.assert_allclose(x[:6], before[:6], atol=1e-12)
    assert np.isclose(P_out[IX, IX], 1.0 + 2.0**2)
    x, _ = fade.output(after, P, 0.5)
    assert np.isclose(x[IX], 2.0 * (1.0 - np.exp(-1.0)))
    np.testing.assert_array_equal(P, np.eye(NX))
    off = CorrectionFade(0.0)
    off.add(before, after)
    np.testing.assert_array_equal(off.output(after, P, 1.0)[0], after)
