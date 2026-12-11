#!/usr/bin/env python
"""Frames and the pinhole. This module does not import the process model."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from evader_py.geom.param_provenance import Record, format_records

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

    name: str = ""
    width: int = 0
    height: int = 0
    theta_h_rad: float = 0.0
    f_px: float = 0.0
    cx: float = 0.0
    cy: float = 0.0
    dist: np.ndarray | None = None
    position_body_m: np.ndarray = field(default_factory=lambda: np.zeros(3))
    rotation_body_from_optical: np.ndarray = field(default_factory=lambda: np.zeros((3, 3)))
    source: str = ""
    status: str = ""

    def matrix(self) -> np.ndarray:
        """The 3×3 pinhole matrix from the focal length and the principal point."""
        return np.array(
            [
                [self.f_px, 0.0, self.cx],
                [0.0, self.f_px, self.cy],
                [0.0, 0.0, 1.0],
            ]
        )

    def records(self) -> list[Record]:
        """One record per camera coefficient, with this geometry's status and source."""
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
        """The record table followed by the source line."""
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
    dist: np.ndarray | None = None,
) -> CameraGeometry:
    """Build a camera geometry, filling the focal length and principal point from the field."""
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
        status="placeholder",
    )


def project_points(
    points_camera: np.ndarray,
    intrinsics: np.ndarray,
    dist: np.ndarray | None = None,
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
    skew = np.array(
        [
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ]
    )
    if math.pi - theta > 1e-4:
        return skew * (theta / (2.0 * math.sin(theta)))
    # Near 180° the skew part vanishes. R = cosθ I + (1 - cosθ) n nᵀ + sinθ [n]×, so the
    # axis comes from the symmetric part, and the sign from what is left of the skew part.
    outer = (rotation + rotation.T) * 0.5 - cosine * np.eye(3)
    column = int(np.argmax(np.diag(outer)))
    axis = outer[:, column] / math.sqrt(max(outer[column, column], 1e-300))
    axis /= np.linalg.norm(axis)
    if float(axis @ skew) < 0.0:
        axis = -axis
    return axis * theta


def numerical_jacobian(
    function: Callable[[np.ndarray], np.ndarray],
    point: np.ndarray,
    eps: float = 1e-6,
) -> np.ndarray:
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


def _distort(xy: np.ndarray, dist: np.ndarray | None) -> np.ndarray:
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


CAMERA_DEFAULT_BASE = "pinhole_camera_v1"
BEACON_DEFAULT_BASE = "planar_led_beacon_v1"


def camera_descriptor(
    geometry: CameraGeometry,
    *,
    base: str = CAMERA_DEFAULT_BASE,
    noise: dict | None = None,
) -> dict:
    """Build the ``camera`` descriptor from ``CameraGeometry``."""
    dist_arr = (
        np.zeros(5, dtype=float) if geometry.dist is None else np.asarray(geometry.dist, float)
    )
    desc: dict = {
        "name": "camera",
        "base": base,
        "params": {
            "camera_name": str(geometry.name),
            "source": str(geometry.source),
            "intrinsics": {
                "fx_px": float(geometry.f_px),
                "fy_px": float(geometry.f_px),
                "cx_px": float(geometry.cx),
                "cy_px": float(geometry.cy),
                "width_px": int(geometry.width),
                "height_px": int(geometry.height),
                "theta_h_rad": float(geometry.theta_h_rad),
            },
            "distortion": {
                "k1": float(dist_arr[0]) if dist_arr.size > 0 else 0.0,
                "k2": float(dist_arr[1]) if dist_arr.size > 1 else 0.0,
                "p1": float(dist_arr[2]) if dist_arr.size > 2 else 0.0,
                "p2": float(dist_arr[3]) if dist_arr.size > 3 else 0.0,
                "k3": float(dist_arr[4]) if dist_arr.size > 4 else 0.0,
            },
            "mount": {
                "offset_body_m": {
                    "x_m": float(geometry.position_body_m[0]),
                    "y_m": float(geometry.position_body_m[1]),
                    "z_m": float(geometry.position_body_m[2]),
                },
                "rotation_body_from_optical": np.asarray(
                    geometry.rotation_body_from_optical, float
                ).tolist(),
            },
        },
    }
    if noise:
        desc["noise"] = dict(noise)
    return desc


def camera_from_descriptor(desc: dict) -> CameraGeometry:
    """Validate and convert a ``camera`` descriptor to ``CameraGeometry``."""
    p = desc["params"]
    intr = p["intrinsics"]
    dist = p["distortion"]
    dist_vals = np.array(
        [float(dist[k]) for k in ("k1", "k2", "p1", "p2", "k3")],
        dtype=float,
    )
    mount = p["mount"]
    off = mount["offset_body_m"]
    rot = np.asarray(mount["rotation_body_from_optical"], dtype=float)
    width = int(intr["width_px"])
    f_px = float(intr["fx_px"])
    theta_h = (
        float(intr["theta_h_rad"])
        if "theta_h_rad" in intr
        else 2.0 * math.atan(width / (2.0 * f_px))
    )
    return CameraGeometry(
        name=str(p.get("camera_name", desc.get("name", "camera"))),
        width=width,
        height=int(intr["height_px"]),
        theta_h_rad=theta_h,
        f_px=f_px,
        cx=float(intr["cx_px"]),
        cy=float(intr["cy_px"]),
        position_body_m=np.array([float(off["x_m"]), float(off["y_m"]), float(off["z_m"])], float),
        rotation_body_from_optical=rot,
        source=str(p.get("source", "descriptor")),
        dist=None if np.allclose(dist_vals, 0.0) else dist_vals,
        status="placeholder",
    )


def save_camera(
    geometry: CameraGeometry,
    path: object,
    *,
    base: str = CAMERA_DEFAULT_BASE,
    noise: dict | None = None,
) -> dict:
    """Write ``models/camera.json`` to ``path``."""
    from pathlib import Path

    from evader_py.host.descriptors import write_descriptor

    desc = camera_descriptor(geometry, base=base, noise=noise)
    write_descriptor(desc, Path(path))
    return desc


def load_camera(path: object) -> tuple[CameraGeometry, dict]:
    """Read and validate ``(CameraGeometry, descriptor)`` from ``models/camera.json``."""
    from pathlib import Path

    from evader_py.host.descriptors import read_descriptor

    desc = read_descriptor(Path(path))
    return camera_from_descriptor(desc), desc


def beacon_descriptor(
    beacon_height_m: float,
    led_positions_body_m: np.ndarray | list[list[float]],
    *,
    base: str = BEACON_DEFAULT_BASE,
) -> dict:
    """Build the ``beacon`` descriptor."""
    layout = np.asarray(led_positions_body_m, dtype=float)
    leds = {
        f"led_{i}": {"x_m": float(pt[0]), "y_m": float(pt[1]), "z_m": float(pt[2])}
        for i, pt in enumerate(layout)
    }
    return {
        "name": "beacon",
        "base": base,
        "params": {
            "beacon_height_m": float(beacon_height_m),
            "led_positions_body_m": leds,
        },
    }


def beacon_from_descriptor(desc: dict) -> tuple[float, np.ndarray]:
    """Validate and convert a ``beacon`` descriptor to ``(beacon_height_m, led_layout_m)``."""
    p = desc["params"]
    leds = p["led_positions_body_m"]
    ordered = [leds[k] for k in sorted(leds, key=lambda s: int(s.split("_")[-1]))]
    layout = np.array(
        [[float(pt["x_m"]), float(pt["y_m"]), float(pt["z_m"])] for pt in ordered], float
    )
    return float(p["beacon_height_m"]), layout


def save_beacon(
    path: object,
    *,
    beacon_height_m: float,
    led_positions_body_m: np.ndarray | list[list[float]],
    base: str = BEACON_DEFAULT_BASE,
) -> dict:
    """Write ``models/beacon.json`` to ``path``."""
    from pathlib import Path

    from evader_py.host.descriptors import write_descriptor

    desc = beacon_descriptor(beacon_height_m, led_positions_body_m, base=base)
    write_descriptor(desc, Path(path))
    return desc


def load_beacon(path: object) -> tuple[float, np.ndarray, dict]:
    """Read and validate ``(beacon_height_m, led_layout_m, descriptor)`` from ``models/beacon.json``."""
    from pathlib import Path

    from evader_py.host.descriptors import read_descriptor

    desc = read_descriptor(Path(path))
    height, layout = beacon_from_descriptor(desc)
    return height, layout, desc
