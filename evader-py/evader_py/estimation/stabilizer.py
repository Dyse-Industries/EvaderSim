"""Observation-level attitude derotation for pursuit-tilt association.

Warps beacon centroids into a yaw-preserving nadir optical frame using the
pinhole map ``u' ~ K (R_ref^T R_cam) K^{-1} u``. Pair with
``nadir_camera_inputs`` so ``Estimator.run`` projects with the matching
virtual camera pose. Pure Python — no ROS imports.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Any

import numpy as np

from evader_py.estimation.attitude_warp import (
    camera_R,
    nadir_base_R,
)
from evader_py.geom.pinhole_frames import optical_mount


def _mount_R(seeds: Any) -> np.ndarray:
    """Body-from-optical mount. Default matches sim bore IR (pitch +90 deg)."""
    mount = getattr(getattr(seeds, "measurement", None), "mount_body_from_optical", None)
    if mount is not None:
        return np.asarray(mount, float).reshape(3, 3)
    return optical_mount(0.0, math.pi / 2.0, 0.0)


def _intrinsics(seeds: Any) -> tuple[float, float, float, float]:
    k = seeds.measurement.camera_intrinsics
    return float(k["fx"]), float(k["fy"]), float(k["cx"]), float(k["cy"])


def _K(fx: float, fy: float, cx: float, cy: float) -> np.ndarray:
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], float)


def nadir_optical_R(
    R_world_from_optical: np.ndarray, R_base_from_optical: np.ndarray
) -> np.ndarray:
    """Yaw-preserving nadir world-from-optical for a fixed downward mount."""
    R = np.asarray(R_world_from_optical, float).reshape(3, 3)
    R_mount = np.asarray(R_base_from_optical, float).reshape(3, 3)
    R_base = R @ R_mount.T
    return camera_R(nadir_base_R(R_base), R_mount)


def correction_optical_R(
    R_world_from_optical: np.ndarray,
    R_base_from_optical: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """``(R_corr, R_ref)`` with ``R_corr = R_ref^T R_cam``."""
    R = np.asarray(R_world_from_optical, float).reshape(3, 3)
    R_ref = nadir_optical_R(R, R_base_from_optical)
    return R_ref.T @ R, R_ref


def warp_centroids(
    centroids: Sequence[Sequence[float]],
    R_corr: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> list[list[float]]:
    """Apply ``u' ~ K R_corr K^{-1} u`` to each centroid."""
    # ``len`` — not truthiness: callers may pass an (N, 2) ndarray.
    if len(centroids) == 0:
        return []
    if np.allclose(R_corr, np.eye(3), atol=1e-12):
        return [[float(u), float(v)] for u, v in centroids]
    homography = _K(fx, fy, cx, cy) @ np.asarray(R_corr, float) @ np.linalg.inv(_K(fx, fy, cx, cy))
    out: list[list[float]] = []
    for u, v in centroids:
        vec = homography @ np.array([float(u), float(v), 1.0], float)
        if abs(float(vec[2])) < 1e-12:
            out.append([float(u), float(v)])
        else:
            out.append([float(vec[0] / vec[2]), float(vec[1] / vec[2])])
    return out


def nadir_camera_inputs(inputs: Sequence[dict], seeds: Any) -> list[dict]:
    """Copy ``inputs`` with each ``camera_rotation_3x3`` replaced by nadir optical."""
    mount = _mount_R(seeds)
    out: list[dict] = []
    for row in inputs:
        R = np.asarray(row["camera_rotation_3x3"], float).reshape(3, 3)
        R_ref = nadir_optical_R(R, mount)
        out.append({**row, "camera_rotation_3x3": R_ref.reshape(9).tolist()})
    return out


def stabilize_observations(
    inputs: Sequence[dict],
    observations: Sequence[dict],
    seeds: Any,
) -> list[dict]:
    """Warp centroids into the nadir optical frame using each step's camera pose.

    ``inputs`` must carry the attitude that produced ``observations`` (full lean).
    Run the filter on ``nadir_camera_inputs(inputs, seeds)`` with the returned
    observations so projection stays consistent with the warp.
    """
    if len(inputs) != len(observations):
        raise ValueError("inputs and observations must have the same length")
    fx, fy, cx, cy = _intrinsics(seeds)
    mount = _mount_R(seeds)
    out: list[dict] = []
    for inp, obs in zip(inputs, observations, strict=True):
        R = np.asarray(inp["camera_rotation_3x3"], float).reshape(3, 3)
        R_corr, _ = correction_optical_R(R, mount)
        raw = obs.get("centroids")
        centroids: Sequence[Sequence[float]] = [] if raw is None else raw
        out.append(
            {
                **obs,
                "centroids": warp_centroids(centroids, R_corr, fx, fy, cx, cy),
            }
        )
    return out
