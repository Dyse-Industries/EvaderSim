#!/usr/bin/env python
"""Frames and the pinhole. This module does not import the process model."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from evader_py.record import Record, format_records

# Gazebo camera (+X look, +Y left, +Z up) to the optical frame
# (x right, y down, z toward the scene).
_R_GZ_FROM_OPTICAL = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ]
)


@dataclass(frozen=True)
class CameraGeometry:
    """Intrinsics and the mount, in the body frame.

    ``rotation_body_from_optical`` maps optical vectors into the body.
    ``position_body_m`` is the optical center. ``dist`` is the OpenCV
    coefficient vector, or None when no calibration is loaded.
    """

    name: str
    width: int
    height: int
    theta_h_rad: float
    f_px: float
    cx: float
    cy: float
    dist: Optional[np.ndarray]
    position_body_m: np.ndarray
    rotation_body_from_optical: np.ndarray
    source: str
    status: str = "placeholder"

    def matrix(self) -> np.ndarray:
        return np.array(
            [
                [self.f_px, 0.0, self.cx],
                [0.0, self.f_px, self.cy],
                [0.0, 0.0, 1.0],
            ]
        )

    def records(self) -> list:
        dist = "unset" if self.dist is None else np.array2string(np.asarray(self.dist), precision=4)
        mount = np.array2string(np.asarray(self.position_body_m, dtype=float), precision=3)
        rows = (
            ("camera", self.name, "", "which camera"),
            ("width", f"{self.width:d}", "px", "image width"),
            ("height", f"{self.height:d}", "px", "image height"),
            ("theta_h", f"{math.degrees(self.theta_h_rad):.1f}", "deg", "full horizontal field"),
            ("f", f"{self.f_px:.4f}", "px", "(width/2) / tan(theta_h/2)"),
            ("cx", f"{self.cx:.1f}", "px", "image center"),
            ("cy", f"{self.cy:.1f}", "px", "image center"),
            ("dist", dist, "", "OpenCV coefficients"),
            ("mount", mount, "m", "optical center in the body"),
        )
        return [
            Record(name, value, unit, self.status, self.source, meaning)
            for name, value, unit, meaning in rows
        ]

    def describe(self) -> str:
        return f"{format_records(self.records())}\n{self.source}"


def focal_px(width: int, theta_h_rad: float) -> float:
    """Focal length in pixels from the full horizontal field."""
    half = theta_h_rad / 2.0
    if half <= 0.0 or half >= math.pi / 2.0:
        raise ValueError("horizontal field has to sit between 0 and 180 degrees")
    return (width / 2.0) / math.tan(half)


def yaw_rotation(phi: float) -> np.ndarray:
    """Map-from-body for a yaw about up. Heading is from map X toward map Y."""
    c, s = math.cos(phi), math.sin(phi)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def sdf_rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """SDF link rotation. Positive pitch takes link +X toward parent -Z."""
    return _rpy(roll, pitch, yaw, nose_up=False)


def body_rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Map-from-body. Positive pitch raises the nose. Positive roll lowers the right side."""
    return _rpy(roll, pitch, yaw, nose_up=True)


def optical_mount(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """SDF link pose to the optical frame. The link looks along its +X, with +Y left and +Z up."""
    return sdf_rotation(roll, pitch, yaw) @ _R_GZ_FROM_OPTICAL


def make_camera(
    name: str,
    width: int,
    height: int,
    theta_h_rad: float,
    position_body_m: np.ndarray,
    rotation_body_from_optical: np.ndarray,
    source: str,
    status: str = "placeholder",
    dist: Optional[np.ndarray] = None,
) -> CameraGeometry:
    return CameraGeometry(
        name=name,
        width=width,
        height=height,
        theta_h_rad=theta_h_rad,
        f_px=focal_px(width, theta_h_rad),
        cx=width / 2.0,
        cy=height / 2.0,
        dist=None if dist is None else np.asarray(dist, dtype=float).copy(),
        position_body_m=np.asarray(position_body_m, dtype=float).copy(),
        rotation_body_from_optical=np.asarray(rotation_body_from_optical, dtype=float).copy(),
        source=source,
        status=status,
    )


def project_points(
    points_camera: np.ndarray,
    intrinsics: np.ndarray,
    dist: Optional[np.ndarray] = None,
) -> np.ndarray:
    """Pinhole projection, with the OpenCV distortion polynomial when ``dist`` is set.

    ``dist`` is ``(k1, k2, p1, p2[, k3[, k4, k5, k6]])``.
    Camera coordinates have z toward the scene. Points with ``z <= 0`` raise.
    """
    points_camera = np.asarray(points_camera, dtype=float).reshape(-1, 3)
    intrinsics = np.asarray(intrinsics, dtype=float).reshape(3, 3)
    if np.any(points_camera[:, 2] <= 0.0):
        raise ValueError("a point is not in front of the camera")
    xy = points_camera[:, :2] / points_camera[:, 2:3]
    xy = _distort(xy, dist)
    return (intrinsics[:2, :2] @ xy.T).T + intrinsics[:2, 2]


def rodrigues(turn: np.ndarray) -> np.ndarray:
    """Rotation vector to a rotation matrix."""
    turn = np.asarray(turn, dtype=float).reshape(3)
    theta = float(np.linalg.norm(turn))
    if theta < 1e-14:
        return np.eye(3) + _hat(turn)
    axis = turn / theta
    skew = _hat(axis)
    return np.eye(3) + math.sin(theta) * skew + (1.0 - math.cos(theta)) * (skew @ skew)


def rodrigues_inverse(rotation: np.ndarray) -> np.ndarray:
    """Rotation matrix to a Rodrigues vector."""
    rotation = np.asarray(rotation, dtype=float).reshape(3, 3)
    cosine = (np.trace(rotation) - 1.0) * 0.5
    cosine = float(np.clip(cosine, -1.0, 1.0))
    theta = math.acos(cosine)
    if theta < 1e-12:
        return np.zeros(3)
    axis = np.array(
        [
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ]
    )
    return axis * (theta / (2.0 * math.sin(theta)))


def numerical_jacobian(function, point: np.ndarray, eps: float = 1e-6) -> np.ndarray:
    """Central-difference Jacobian of a vector-valued function."""
    point = np.asarray(point, dtype=float)
    base = np.asarray(function(point), dtype=float).reshape(-1)
    jacobian = np.zeros((base.size, point.size))
    for i in range(point.size):
        step = np.zeros(point.size)
        step[i] = eps
        hi = np.asarray(function(point + step), dtype=float).reshape(-1)
        lo = np.asarray(function(point - step), dtype=float).reshape(-1)
        jacobian[:, i] = (hi - lo) / (2.0 * eps)
    return jacobian


def self_check() -> None:
    """Pinhole checks. Not a vehicle trial."""
    intrinsics = np.array([[100.0, 0.0, 50.0], [0.0, 100.0, 40.0], [0.0, 0.0, 1.0]])
    on_axis = project_points(np.array([[0.0, 0.0, 5.0]]), intrinsics)
    if not np.allclose(on_axis, [[50.0, 40.0]]):
        raise AssertionError("an on-axis point is not the principal point")
    off_axis = project_points(np.array([[1.0, 0.0, 10.0]]), intrinsics)
    if not np.allclose(off_axis, [[60.0, 40.0]]):
        raise AssertionError("pinhole scale")
    undistorted = project_points(np.array([[1.0, 0.0, 10.0]]), intrinsics, np.zeros(4))
    if not np.allclose(undistorted, off_axis):
        raise AssertionError("a zero distortion polynomial changed the pixel")
    distorted = project_points(np.array([[1.0, 0.0, 10.0]]), intrinsics, np.array([-0.2, 0.0, 0.0, 0.0]))
    if distorted[0, 0] >= off_axis[0, 0]:
        raise AssertionError("negative k1 did not pull the pixel inward")
    look = sdf_rotation(0.0, math.pi / 2.0, 0.0) @ np.array([1.0, 0.0, 0.0])
    if not np.allclose(look, [0.0, 0.0, -1.0], atol=1e-12):
        raise AssertionError("SDF +90° pitch does not point link +X down")
    nose = body_rotation(0.0, 0.2, 0.0) @ np.array([1.0, 0.0, 0.0])
    if nose[2] <= 0.0:
        raise AssertionError("positive body pitch does not raise the nose")


def _rpy(roll: float, pitch: float, yaw: float, nose_up: bool) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    if nose_up:
        ry = np.array([[cp, 0.0, -sp], [0.0, 1.0, 0.0], [sp, 0.0, cp]])
    else:
        ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _distort(xy: np.ndarray, dist: Optional[np.ndarray]) -> np.ndarray:
    if dist is None:
        return xy
    coeff = np.zeros(8)
    dist = np.asarray(dist, dtype=float).reshape(-1)
    if dist.size == 0:
        return xy
    if dist.size not in (4, 5, 8):
        raise ValueError("dist must have 4, 5, or 8 OpenCV coefficients")
    coeff[: dist.size] = dist
    k1, k2, p1, p2, k3, k4, k5, k6 = coeff
    x = xy[:, 0]
    y = xy[:, 1]
    r2 = x * x + y * y
    r4 = r2 * r2
    r6 = r4 * r2
    radial = (1.0 + k1 * r2 + k2 * r4 + k3 * r6) / (1.0 + k4 * r2 + k5 * r4 + k6 * r6)
    x2 = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    y2 = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
    return np.column_stack([x2, y2])


def _hat(turn: np.ndarray) -> np.ndarray:
    x, y, z = (float(v) for v in turn)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
