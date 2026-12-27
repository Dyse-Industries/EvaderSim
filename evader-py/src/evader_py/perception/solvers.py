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
    if thresh <= 0:
        mask = np.ones(img.shape, dtype=np.uint8)
    else:
        _, mask = cv2.threshold(img, thresh - 1, 1, cv2.THRESH_BINARY)
    rx, ry, rw, rh = cv2.boundingRect(mask)
    if rw == 0 or rh == 0:
        return np.empty((0, 2), dtype=float)
    roi_mask = mask[ry : ry + rh, rx : rx + rw]
    roi_img = img[ry : ry + rh, rx : rx + rw]
    n_lbl, labels, stats, _ = cv2.connectedComponentsWithStats(roi_mask)
    pts: list[list[float]] = []
    for lbl in range(1, n_lbl):
        area = int(stats[lbl, cv2.CC_STAT_AREA])
        if area < min_area or (max_area is not None and area > max_area):
            continue
        x0 = int(stats[lbl, cv2.CC_STAT_LEFT])
        y0 = int(stats[lbl, cv2.CC_STAT_TOP])
        w_box = int(stats[lbl, cv2.CC_STAT_WIDTH])
        h_box = int(stats[lbl, cv2.CC_STAT_HEIGHT])
        sub_lbl = labels[y0 : y0 + h_box, x0 : x0 + w_box]
        sub_img = roi_img[y0 : y0 + h_box, x0 : x0 + w_box]
        ys, xs = np.where(sub_lbl == lbl)
        w = sub_img[ys, xs].astype(float)
        total = float(np.sum(w))
        if total <= 0.0:
            continue
        pts.append(
            [float(rx + x0 + np.sum(xs * w) / total), float(ry + y0 + np.sum(ys * w) / total)]
        )
    return np.array(pts, dtype=float) if pts else np.empty((0, 2), dtype=float)


def _cyclic_order(pts_2d: np.ndarray, *, reverse: bool = False) -> list[int]:
    c = pts_2d.mean(axis=0)
    order = np.argsort(np.arctan2(pts_2d[:, 1] - c[1], pts_2d[:, 0] - c[0])).tolist()
    return order[::-1] if reverse else order


def _planar_convex_ccw(obj_pts: np.ndarray) -> list[int] | None:
    """Return CCW vertex indices if ``obj_pts`` is planar and strictly convex, else ``None``."""
    if float(np.ptp(obj_pts[:, 2])) > 1e-6:
        return None
    hull = cv2.convexHull(obj_pts[:, :2].astype(np.float32), returnPoints=False)
    if hull is None or len(hull) != len(obj_pts):
        return None
    return _cyclic_order(obj_pts[:, :2], reverse=False)


def _candidate_perms(
    pts: np.ndarray, subset: tuple[int, ...], obj_ccw: list[int] | None
) -> list[tuple[int, ...]]:
    """Candidate blob-to-LED assignments for ``subset``.

    A planar convex constellation facing the camera (``R_cr[2, 2] < 0``) preserves cyclic
    order with reversed 2D handedness, reducing ``N!`` permutations to ``N`` cyclic shifts.
    """
    if obj_ccw is None:
        return list(permutations(subset))
    n = len(subset)
    sub_arr = pts[list(subset)]
    img_cw = [subset[i] for i in _cyclic_order(sub_arr, reverse=True)]
    out: list[tuple[int, ...]] = []
    for shift in range(n):
        perm = [0] * n
        for k, led_idx in enumerate(obj_ccw):
            perm[led_idx] = img_cw[(k + shift) % n]
        out.append(tuple(perm))
    return out


class BeaconPnpSolver:
    """Cached N-LED SQPnP solver: precomputes ``K``, ``obj_pts``, and cyclic order once."""

    def __init__(
        self,
        beacon: BeaconParams,
        cam: CameraParams,
        dist: np.ndarray | None = None,
        *,
        max_reproj_px: float = 5.0,
        max_blobs: int = 8,
    ) -> None:
        """Precompute static beacon geometry and camera intrinsics."""
        self.obj_pts = np.ascontiguousarray(beacon.points, dtype=float)
        self.n_leds = len(self.obj_pts)
        self.K = np.array(
            [[cam.fx, 0.0, cam.cx], [0.0, cam.fy, cam.cy], [0.0, 0.0, 1.0]],
            dtype=float,
        )
        self.dist = None if dist is None else np.ascontiguousarray(dist, dtype=float)
        self.min_depth_m = float(cam.min_depth_m)
        self.max_reproj_px = float(max_reproj_px)
        self.max_blobs = int(max_blobs)
        self.early_accept_px = min(0.5, 0.25 * self.max_reproj_px)
        self.obj_ccw = _planar_convex_ccw(self.obj_pts) if self.n_leds >= 4 else None

    def solve(self, det_pts: np.ndarray) -> tuple[np.ndarray, np.ndarray, list[int], float] | None:
        """Solve N-LED beacon PnP in the camera optical frame."""
        pts = np.asarray(det_pts, dtype=float).reshape(-1, 2)
        n_det = len(pts)
        if n_det < self.n_leds or self.n_leds < 4 or n_det > self.max_blobs:
            return None
        best: tuple[float, np.ndarray, np.ndarray, tuple[int, ...]] | None = None
        for subset in combinations(range(n_det), self.n_leds):
            for perm in _candidate_perms(pts, subset, self.obj_ccw):
                img_pts = pts[list(perm)]
                ok, rvec, tvec = cv2.solvePnP(
                    self.obj_pts, img_pts, self.K, self.dist, flags=cv2.SOLVEPNP_SQPNP
                )
                if not ok or float(tvec[2, 0]) <= self.min_depth_m:
                    continue
                R_cr, _ = cv2.Rodrigues(rvec)
                if float(R_cr[2, 2]) >= 0.0:
                    continue
                proj, _ = cv2.projectPoints(self.obj_pts, rvec, tvec, self.K, self.dist)
                err = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - img_pts, axis=1)))
                if best is None or err < best[0]:
                    best = (err, R_cr, tvec.reshape(3), perm)
                    if err <= self.early_accept_px:
                        break
            if best is not None and best[0] <= self.early_accept_px:
                break
        if best is None or best[0] > self.max_reproj_px:
            return None
        err, R_cr, t_cr, perm = best
        led_ids = [-1] * n_det
        for led_idx, blob_idx in enumerate(perm):
            led_ids[blob_idx] = led_idx
        return R_cr, t_cr, led_ids, err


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
    return BeaconPnpSolver(
        beacon, cam, dist=dist, max_reproj_px=max_reproj_px, max_blobs=max_blobs
    ).solve(det_pts)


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
