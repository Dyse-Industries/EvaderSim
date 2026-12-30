"""Unit tests for IR LED centroid detection and cyclic-order SQPnP solver."""

from __future__ import annotations

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from evader_py.perception.model import BeaconParams, CameraParams
from evader_py.perception.solvers import detect_led_centroids, solve_beacon_pnp_camera


def test_detect_led_centroids_blank_and_weighted() -> None:
    """Blank frame returns empty; active blobs return exact intensity-weighted centroids."""
    blank = np.zeros((400, 640), dtype=np.uint8)
    assert detect_led_centroids(blank, thresh=200, min_area=1).shape == (0, 2)

    img = np.zeros((800, 1280), dtype=np.uint8)
    img[100, 200] = 200
    img[100, 201] = 250
    img[500, 900] = 240
    pts = detect_led_centroids(img, thresh=200, min_area=1)
    assert len(pts) == 2
    expected_u = (200 * 200.0 + 201 * 250.0) / 450.0
    assert np.allclose(pts[0], [expected_u, 100.0], atol=1e-9)
    assert np.allclose(pts[1], [900.0, 500.0], atol=1e-9)


def test_solve_beacon_pnp_camera_cyclic_order_recovery() -> None:
    """Cyclic-order SQPnP recovers pose and LED IDs across random poses and shuffled blobs."""
    beacon = BeaconParams(
        leds_beacon_m=(
            (0.02, -0.1, 0.12),
            (0.02, 0.1, 0.12),
            (0.1932, 0.0, 0.12),
            (-0.18, -0.1, 0.12),
        )
    )
    cam = CameraParams(width_px=1280, height_px=800, fx=600.0, fy=600.0, cx=640.0, cy=400.0)
    K = np.array([[600.0, 0.0, 640.0], [0.0, 600.0, 400.0], [0.0, 0.0, 1.0]])
    rng = np.random.default_rng(42)

    for _ in range(30):
        R = Rotation.from_euler(
            "xyz",
            [rng.uniform(-0.6, 0.6), rng.uniform(-0.6, 0.6), rng.uniform(-np.pi, np.pi)],
        ).as_matrix()
        R_cr = np.diag([1.0, -1.0, -1.0]) @ R
        t_cr = np.array([rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5), rng.uniform(4.0, 12.0)])
        rvec, _ = cv2.Rodrigues(R_cr)
        uv, _ = cv2.projectPoints(beacon.points, rvec, t_cr, K, None)
        uv = uv.reshape(-1, 2)
        order = rng.permutation(4)
        shuffled = uv[order]
        sol = solve_beacon_pnp_camera(shuffled, beacon, cam, max_reproj_px=2.0)
        assert sol is not None
        R_est, t_est, led_ids, err = sol
        assert err < 0.05
        assert led_ids == order.tolist()
        pts_true = (R_cr @ beacon.points.T).T + t_cr
        pts_est = (R_est @ beacon.points.T).T + t_est
        assert np.allclose(pts_est, pts_true, atol=2e-2)
