"""Unit tests for the perception module (Beacon, Camera, Detector)."""

from __future__ import annotations

import numpy as np

from evader_py.perception import (
    BeaconParams,
    CameraModel,
    CameraParams,
    DetectorParams,
    PerceptionModel,
)


def test_camera_project_and_jacobian() -> None:
    """Project 3D points and verify analytical Jacobian."""
    cam = CameraModel(CameraParams())
    R_wc = np.eye(3)
    t_wc = np.zeros(3)
    pt_cam = np.array([[0.5, -0.25, 4.0]])

    _uv, visible, pts_cam = cam.project(pt_cam, R_wc, t_wc)
    assert visible.tolist() == [True]
    np.testing.assert_allclose(pts_cam, pt_cam)

    J = cam.project_jacobian_cam(pt_cam[0])
    eps = 1e-6
    J_fd = np.zeros((2, 3), dtype=float)
    for i in range(3):
        d = np.zeros(3)
        d[i] = eps
        uv_p, _, _ = cam.project(pt_cam + d, R_wc, t_wc)
        uv_m, _, _ = cam.project(pt_cam - d, R_wc, t_wc)
        J_fd[:, i] = (uv_p[0] - uv_m[0]) / (2.0 * eps)

    np.testing.assert_allclose(J, J_fd, atol=1e-6)


def test_perception_observe_and_simulate_pixels() -> None:
    """Observe and simulate pixel measurements."""
    perception = PerceptionModel(
        beacon=BeaconParams(),
        camera=CameraParams(),
        detector=DetectorParams(pixel_std_px=1.0, dropout_prob=0.0, max_range_m=20.0),
    )
    rover_pos = np.array([0.0, 0.0, 5.0])
    rover_rpy = np.zeros(3)
    R_wc = np.eye(3)
    t_wc = np.zeros(3)

    n_leds = len(perception.beacon.points)
    uv, visible = perception.observe_pixels(rover_pos, rover_rpy, R_wc, t_wc)
    assert uv.shape == (n_leds, 2)
    assert visible.all()

    rng = np.random.default_rng(42)
    noisy_uv, keep = perception.simulate_pixels(rover_pos, rover_rpy, R_wc, t_wc, rng)
    assert noisy_uv.shape == (n_leds, 2)
    assert keep.all()
    assert not np.allclose(noisy_uv, uv)
