"""IR LED centroid detection and PnP beacon pose solvers."""

from __future__ import annotations

from itertools import combinations, permutations

import cv2
import numpy as np

from evader_py.perception.model import BeaconParams, CameraParams


def detect_led_centroids(
    img: np.ndarray,
    thresh: int = 120,
    min_area: int = 2,
    max_area: int | None = None,
) -> np.ndarray:
    """Detect intensity-weighted LED centroids ``(N, 2)`` in ``(u, v)`` pixels."""
    mask = (img >= thresh).astype(np.uint8)
    n_lbl, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    pts: list[list[float]] = []
    for lbl in range(1, n_lbl):
        area = int(stats[lbl, cv2.CC_STAT_AREA])
        if area < min_area or (max_area is not None and area > max_area):
            continue
        ys, xs = np.where(labels == lbl)
        w = img[ys, xs].astype(float)
        total = float(np.sum(w))
        if total <= 0.0:
            continue
        pts.append([float(np.sum(xs * w) / total), float(np.sum(ys * w) / total)])
    return np.array(pts, dtype=float) if pts else np.empty((0, 2), dtype=float)


def solve_beacon_pnp_camera(
    det_pts: np.ndarray,
    beacon: BeaconParams,
    cam: CameraParams,
    dist: np.ndarray | None = None,
    max_reproj_px: float = 5.0,
    max_blobs: int = 8,
) -> tuple[np.ndarray, np.ndarray, list[int], float] | None:
    """Solve N-LED beacon PnP in the camera optical frame.

    Handles ``len(det_pts) >= n_leds`` (up to ``max_blobs``) and enforces that the
    beacon is in front of and facing the camera (``R_cr[2, 2] < 0``).

    Returns ``(R_cr, t_cr, led_ids, reproj_err_px)`` or ``None``.
    """
    pts = np.asarray(det_pts, dtype=float).reshape(-1, 2)
    obj_pts = beacon.points.astype(float)
    n_leds = len(obj_pts)
    n_det = len(pts)
    if n_det < n_leds or n_leds < 4 or n_det > max_blobs:
        return None
    K = np.array(
        [[cam.fx, 0.0, cam.cx], [0.0, cam.fy, cam.cy], [0.0, 0.0, 1.0]],
        dtype=float,
    )
    best: tuple[float, np.ndarray, np.ndarray, tuple[int, ...]] | None = None
    for subset in combinations(range(n_det), n_leds):
        for perm in permutations(subset):
            img_pts = pts[list(perm)]
            ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_SQPNP)
            if not ok or float(tvec[2, 0]) <= cam.min_depth_m:
                continue
            R_cr, _ = cv2.Rodrigues(rvec)
            if float(R_cr[2, 2]) >= 0.0:
                continue
            proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, dist)
            err = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - img_pts, axis=1)))
            if best is None or err < best[0]:
                best = (err, R_cr, tvec.reshape(3), perm)
    if best is None or best[0] > max_reproj_px:
        return None
    err, R_cr, t_cr, perm = best
    led_ids = [-1] * n_det
    for led_idx, blob_idx in enumerate(perm):
        led_ids[blob_idx] = led_idx
    return R_cr, t_cr, led_ids, err


def solve_beacon_pnp(
    det_pts: np.ndarray,
    beacon: BeaconParams,
    cam: CameraParams,
    R_wc: np.ndarray,
    t_wc: np.ndarray,
    max_reproj_px: float = 5.0,
    dist: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray, float] | None:
    """Solve 4-LED beacon PnP and return ``(pos_world, rpy_world, reproj_err_px)``."""
    sol = solve_beacon_pnp_camera(det_pts, beacon, cam, dist=dist, max_reproj_px=max_reproj_px)
    if sol is None:
        return None
    R_cr, t_cr, _led_ids, err = sol
    pos_world = t_wc + R_wc @ t_cr
    R_wr = R_wc @ R_cr
    roll_world = float(np.arctan2(R_wr[2, 1], R_wr[2, 2]))
    pitch_world = float(np.arcsin(float(np.clip(-R_wr[2, 0], -1.0, 1.0))))
    yaw_world = float(np.arctan2(R_wr[1, 0], R_wr[0, 0]))
    rpy_world = np.array([roll_world, pitch_world, yaw_world], dtype=float)
    return pos_world, rpy_world, err
