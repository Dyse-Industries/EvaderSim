"""Unit coverage for IR beacon detect + solve (the path the ROS detector calls)."""

from __future__ import annotations

import cv2
import numpy as np

from evader_py.estimation import beacon_detector as beacon
from evader_py.estimation.defaults import (
    SIM_LED_LAYOUT_BODY,
    SIM_LED_TRIANGLES,
    bore_camera,
)


def _K_dist() -> tuple[np.ndarray, np.ndarray]:
    geom = bore_camera()
    return geom.matrix(), np.zeros(5)


def _limits() -> beacon.SolveLimits:
    # Match beacon_detector bring-up defaults.
    return beacon.SolveLimits(gate_px=3.0, max_rms_px=1.0, min_matched=4)


def _project_leds(
    R_cam_from_beacon: np.ndarray, t_cam: np.ndarray, K: np.ndarray, dist: np.ndarray
) -> np.ndarray:
    rvec, _ = cv2.Rodrigues(np.asarray(R_cam_from_beacon, float))
    tvec = np.asarray(t_cam, float).reshape(3, 1)
    proj, _ = cv2.projectPoints(SIM_LED_LAYOUT_BODY, rvec, tvec, K, dist)
    return proj.reshape(-1, 2)


def _render_leds(points_uv: np.ndarray, width: int, height: int, sigma: float = 1.2) -> np.ndarray:
    """Sub-pixel Gaussian blobs so intensity-weighted centroids recover the seeds."""
    img = np.zeros((height, width), np.float64)
    rad = int(np.ceil(3.0 * sigma))
    peak = 255.0
    for u, v in points_uv:
        x0 = int(np.floor(u)) - rad
        y0 = int(np.floor(v)) - rad
        x1 = int(np.ceil(u)) + rad
        y1 = int(np.ceil(v)) + rad
        xs = np.arange(max(0, x0), min(width, x1 + 1))
        ys = np.arange(max(0, y0), min(height, y1 + 1))
        if xs.size == 0 or ys.size == 0:
            continue
        xx, yy = np.meshgrid(xs, ys)
        img[np.ix_(ys, xs)] += peak * np.exp(-((xx - u) ** 2 + (yy - v) ** 2) / (2.0 * sigma**2))
    return np.clip(img, 0, 255).astype(np.uint8)


def test_detect_leds_recovers_centroids() -> None:
    """Detect leds recovers centroids."""
    geom = bore_camera()
    seeds = np.array([[320.4, 200.6], [400.1, 210.3], [360.0, 280.8], [300.2, 250.0]])
    img = _render_leds(seeds, geom.width, geom.height)
    pts = beacon.detect_leds(img, threshold=200, min_area=1, max_area=400)
    assert len(pts) == len(seeds)
    d = np.linalg.norm(seeds[:, None, :] - pts[None, :, :], axis=2)
    assert float(np.max(d.min(axis=1))) < 0.35


def test_detect_leds_blank_is_empty() -> None:
    """Detect leds blank is empty."""
    img = np.zeros((80, 128), np.uint8)
    assert beacon.detect_leds(img, threshold=200, min_area=1, max_area=400).shape == (0, 2)


def test_solve_beacon_on_exact_pixels() -> None:
    """Solve beacon on exact pixels."""
    K, dist = _K_dist()
    # Beacon ~10 m below a near-nadir camera, slight offset.
    R = np.diag([1.0, -1.0, -1.0])
    t = np.array([0.5, -0.2, 10.0])
    pts = _project_leds(R, t, K, dist)
    sol = beacon.solve_beacon(pts, SIM_LED_LAYOUT_BODY, K, dist, SIM_LED_TRIANGLES, _limits())
    assert sol is not None
    _R_hat, t_hat, ids, rms = sol
    assert sum(i >= 0 for i in ids) >= 4
    assert rms < 1e-3
    assert float(np.linalg.norm(t_hat - t)) < 1e-3


def test_solve_beacon_rejects_blank() -> None:
    """Solve beacon rejects blank."""
    K, dist = _K_dist()
    assert (
        beacon.solve_beacon(
            np.zeros((0, 2)), SIM_LED_LAYOUT_BODY, K, dist, SIM_LED_TRIANGLES, _limits()
        )
        is None
    )


def test_full_pipeline_render_detect_solve() -> None:
    """Full pipeline render detect solve."""
    geom = bore_camera()
    K, dist = _K_dist()
    R = np.diag([1.0, -1.0, -1.0])
    t = np.array([0.1, 0.3, 12.0])
    truth_px = _project_leds(R, t, K, dist)
    img = _render_leds(truth_px, geom.width, geom.height)
    pts = beacon.detect_leds(img, threshold=200, min_area=1, max_area=400)
    sol = beacon.solve_beacon(pts, SIM_LED_LAYOUT_BODY, K, dist, SIM_LED_TRIANGLES, _limits())
    assert sol is not None
    _, t_hat, ids, rms = sol
    assert sum(i >= 0 for i in ids) >= 4
    assert rms <= 1.0
    assert float(np.linalg.norm(t_hat - t)) < 0.75
