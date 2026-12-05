"""Attitude derotation for downward camera frames.

Warps an image so measured camera lean matches a nadir (or smoothed)
reference via the pinhole map ``u' ~ K R_corr K^{-1} u``. Used by the
companion ``bore_stabilize`` node before beacon detection and FPV.
"""

from __future__ import annotations

import math

import numpy as np

from evader_py.estimation.beacon import quat_to_matrix, quat_xyzw
from evader_py.geom.geometry import body_rotation, yaw_rotation


def quat_to_R(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Rotation matrix of a unit quaternion ``(x, y, z, w)``."""
    return quat_to_matrix(float(x), float(y), float(z), float(w))


def rpy_to_R(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Map-from-body from ENU roll, pitch, yaw."""
    return body_rotation(float(roll), float(pitch), float(yaw))


def R_to_rpy(rotation: np.ndarray) -> tuple[float, float, float]:
    """ENU roll, pitch, yaw from a map-from-body rotation matrix."""
    return _quat_to_rpy(*quat_xyzw(np.asarray(rotation, float)))


def camera_R(R_world_from_base: np.ndarray, R_base_from_optical: np.ndarray) -> np.ndarray:
    """World-from-optical = world-from-base composed with the fixed mount."""
    return np.asarray(R_world_from_base, float) @ np.asarray(R_base_from_optical, float)


def nadir_base_R(R_world_from_base: np.ndarray) -> np.ndarray:
    """Yaw-only world-from-base (roll = pitch = 0)."""
    _, _, yaw = R_to_rpy(R_world_from_base)
    return yaw_rotation(yaw)


def clamp_corr_R(R_corr: np.ndarray, clamp_rad: float) -> np.ndarray:
    """Limit the rotation angle of ``R_corr`` (axis–angle), preserving the axis."""
    from evader_py.geom.geometry import rodrigues, rodrigues_inverse

    limit = abs(float(clamp_rad))
    R = np.asarray(R_corr, float).reshape(3, 3)
    if not math.isfinite(limit) or limit <= 0.0:
        return np.eye(3)
    turn = rodrigues_inverse(R)
    angle = float(np.linalg.norm(turn))
    if angle <= limit or angle < 1e-14:
        return R
    return rodrigues(turn * (limit / angle))


def correction_from_base(
    R_world_from_base: np.ndarray,
    R_base_from_optical: np.ndarray,
    *,
    ref: str = "nadir",
    R_smooth: np.ndarray | None = None,
    clamp_rad: float = math.radians(25.0),
    smooth_alpha: float = 0.1,
) -> tuple[np.ndarray, np.ndarray, np.ndarray | None]:
    """Correction and reference world-from-optical from base attitude + mount.

    Returns ``(R_corr, R_world_from_optical_ref, R_smooth_next)``.
    """
    R_base = np.asarray(R_world_from_base, float).reshape(3, 3)
    R_mount = np.asarray(R_base_from_optical, float).reshape(3, 3)
    R_cam = camera_R(R_base, R_mount)
    kind = str(ref).strip().lower()
    if kind == "nadir":
        R_ref = camera_R(nadir_base_R(R_base), R_mount)
        R_corr = clamp_corr_R(R_ref.T @ R_cam, clamp_rad)
        return R_corr, R_ref, None
    if kind == "smooth":
        if R_smooth is None:
            R_ref = R_cam.copy()
        else:
            R_ref = _slerp_R(np.asarray(R_smooth, float), R_cam, float(smooth_alpha))
        R_corr = clamp_corr_R(R_ref.T @ R_cam, clamp_rad)
        return R_corr, R_ref, R_ref
    raise ValueError(f"unknown attitude ref {ref!r}")


def stabilized_mount_R(
    R_world_from_base: np.ndarray, R_world_from_optical_ref: np.ndarray
) -> np.ndarray:
    """Base-from-stabilized-optical so TF matches the warped image geometry."""
    return np.asarray(R_world_from_base, float).T @ np.asarray(R_world_from_optical_ref, float)


def attitude_warp(
    img: np.ndarray,
    R_corr: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> np.ndarray:
    """Apply ``u' ~ K R_corr K^{-1} u``. Identity ``R_corr`` returns ``img``."""
    import cv2

    R = np.asarray(R_corr, float).reshape(3, 3)
    if np.allclose(R, np.eye(3), atol=1e-12):
        return img
    k = np.array([[float(fx), 0.0, float(cx)], [0.0, float(fy), float(cy)], [0.0, 0.0, 1.0]])
    homography = k @ R @ np.linalg.inv(k)
    return cv2.warpPerspective(
        img,
        homography,
        (img.shape[1], img.shape[0]),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0,
    )


def K_from_size(width: int, height: int, hfov_rad: float) -> tuple[float, float, float, float]:
    """``(fx, fy, cx, cy)`` with square pixels and principal point at the centre."""
    from evader_py.geom.geometry import focal_px

    fx = focal_px(int(width), float(hfov_rad))
    return fx, fx, 0.5 * (int(width) - 1), 0.5 * (int(height) - 1)


def _quat_to_rpy(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


def _slerp_R(R0: np.ndarray, R1: np.ndarray, alpha: float) -> np.ndarray:
    """Spherical blend from ``R0`` toward ``R1`` with weight ``alpha`` in [0, 1]."""
    a = max(0.0, min(1.0, float(alpha)))
    q0 = np.array(quat_xyzw(R0), float)
    q1 = np.array(quat_xyzw(R1), float)
    if float(np.dot(q0, q1)) < 0.0:
        q1 = -q1
    # Normalized linear blend is enough for small attitude steps at camera rate.
    q = (1.0 - a) * q0 + a * q1
    n = float(np.linalg.norm(q))
    if n < 1e-12:
        return np.asarray(R1, float).copy()
    q = q / n
    return quat_to_R(*q)
