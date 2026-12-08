"""Shared camera-pose term of the pixel R (tilt-scaled whole-frame shift)."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest

from evader_py.estimation import ekf
from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model
from evader_py.estimation.defaults import SIM_LED_LAYOUT_BODY, bore_camera, example_parameters
from evader_py.estimation.ekf_measurement import camera_pose_sigma
from evader_py.host.analyze import bag_analyze_cli as cli
from evader_py.host.analyze.bag_filter_replay import _camera_pose_sigma

HEIGHT = 0.13
CAM_POS = np.array([0.0, 3.0, 20.0])
DOWN = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])  # optical z straight down


def _tilted(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]) @ DOWN


def _draft(**kwargs: tuple[float, float]) -> ekf.PixelUpdate:
    process = Model(example_parameters(), 1 / 30, KINEMATIC, RK2)
    state = process.initial(preload=(0.0, 0.0), X=0.0, Y=3.0, phi=1.5708)
    estimate = ekf.with_calibration(
        ekf.Estimate(state.names, state.values, np.eye(process.n) * 1e-4)
    )
    geometry = replace(bore_camera(), dist=None)
    return ekf.pixel_draft(estimate, SIM_LED_LAYOUT_BODY, CAM_POS, DOWN, geometry, HEIGHT, **kwargs)


def test_sigma_is_the_base_when_level_and_grows_with_tilt() -> None:
    """Straight down gives the base std; a 0.2 rad lean adds 0.2 x per-radian on each axis."""
    assert camera_pose_sigma(DOWN, (6.0, 4.0), (25.0, 11.0)) == pytest.approx((6.0, 4.0))
    assert camera_pose_sigma(_tilted(0.2), (6.0, 4.0), (25.0, 11.0)) == pytest.approx((11.0, 6.2))


def test_default_draft_keeps_r_diagonal() -> None:
    """Without the camera-pose term, R is cam_sigma_px squared on the diagonal."""
    draft = _draft()
    sigma = ekf.BRINGUP_SIGMA_C_PX
    np.testing.assert_allclose(draft.covariance, sigma**2 * np.eye(draft.covariance.shape[0]))


def test_shared_term_couples_every_led_on_the_same_axis_only() -> None:
    """The shared block adds su² between every pair of u rows and sv² between v rows, none across."""
    draft = _draft(camera_pose_sigma_px=(6.0, 4.0), camera_pose_sigma_per_rad_px=(25.0, 11.0))
    cov = draft.covariance
    n = cov.shape[0] // 2
    assert n >= 2
    sigma = ekf.BRINGUP_SIGMA_C_PX
    assert cov[0, 2] == pytest.approx(36.0)  # u of LED 0 with u of LED 1
    assert cov[1, 3] == pytest.approx(16.0)  # v with v
    assert cov[0, 1] == pytest.approx(0.0)  # u with v
    assert cov[0, 0] == pytest.approx(sigma**2 + 36.0)
    assert np.linalg.eigvalsh(cov).min() > 0.0


def test_replay_reads_the_r_keys_from_the_resolved_parameters() -> None:
    """The bag CLI keeps cam_sigma_px and the camera-pose keys; the replay reads them."""
    values = {
        "process_dt_s": 1 / 30,
        "gate_px": 15.0,
        "initial_std": [0.05, 0.05, 0.02, 0.5],
        "lost_after_s": 30.0,
        "steer_channel": 1,
        "throttle_channel": 3,
        "steer_rc": [1000, 1500, 2000, 30],
        "throttle_rc": [1000, 1500, 2000, 30],
        "steering_reversed_when_reversing": True,
        "cam_sigma_px": 4.0,
        "cam_pose_sigma_px": [6.0, 4.0],
        "cam_pose_sigma_per_rad_px": [25.0, 11.0],
    }
    coerced, problems = cli._coerce(values)
    assert not problems
    assert coerced["cam_sigma_px"] == 4.0
    assert _camera_pose_sigma(coerced) == ((6.0, 4.0), (25.0, 11.0))
    del values["cam_pose_sigma_px"], values["cam_pose_sigma_per_rad_px"]
    coerced, problems = cli._coerce(values)
    assert not problems
    assert _camera_pose_sigma(coerced) == ((0.0, 0.0), (0.0, 0.0))
