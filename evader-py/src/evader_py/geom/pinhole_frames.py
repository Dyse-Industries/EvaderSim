#!/usr/bin/env python
"""Frames and the pinhole. This module does not import the process model."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation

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
    return Rotation.from_euler("xyz", (roll, pitch, yaw)).as_matrix()


def body_rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Map-from-body. Positive pitch raises the nose. Positive roll lowers the right side."""
    return Rotation.from_euler("xyz", (roll, -pitch, yaw)).as_matrix()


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


def load_camera(path: object) -> tuple[CameraGeometry, dict]:
    """Read and validate ``(CameraGeometry, descriptor)`` from ``models/camera.json``."""
    import json
    from pathlib import Path

    desc = json.loads(Path(path).read_text(encoding="utf-8"))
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
