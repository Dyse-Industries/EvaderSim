"""Analytical quadrotor velocity/attitude plant for camera-frame dynamics."""

from __future__ import annotations

from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from .rover import G, wrap_pi

# State indices: [px, py, pz, vx, vy, vz, roll, pitch, yaw]
QPX, QPY, QPZ, QVX, QVY, QVZ, QROLL, QPITCH, QYAW = range(9)
QNX = 9
QNU = 4  # [vx_cmd, vy_cmd, vz_cmd, yaw_rate_cmd]


@dataclass(frozen=True)
class QuadParams:
    """Quad plant parameters: velocity lag, drag, tilt cap, and camera mount."""

    vel_xy_time_constant_s: float = 0.6
    vel_z_time_constant_s: float = 0.5
    att_time_constant_s: float = 0.15
    drag_xy: float = 0.25  # 1/s linear drag
    max_tilt_rad: float = 0.35  # ~20 deg tilt cap
    max_speed_xy_mps: float = 8.0
    max_speed_z_mps: float = 3.0
    nav_pos_std_m: float = 0.15  # EKF/GPS navigation error (for sim noise)
    nav_att_std_rad: float = 0.015  # IMU attitude error (for sim noise / R)
    # Camera mount relative to quad body (FRD or FLU — pick one convention and stick to it)
    cam_offset_body_m: tuple[float, float, float] = (0.0, 0.0, -0.05)
    cam_rpy_body_rad: tuple[float, float, float] = (0.0, -np.pi / 2, 0.0)  # bore-down

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> QuadParams:
        """Load known fields from a dict, ignoring extra keys."""
        valid = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in data.items() if k in valid})

    @classmethod
    def from_yaml(cls, path: str | Path, section: str | None = None) -> QuadParams:
        """Load params from a YAML file, optionally under a nested top-level key."""
        with Path.open(Path(path), encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}
        if section is not None:
            raw = raw[section]
        return cls.from_dict(raw)


class Quad:
    """Pure functional quad velocity/attitude plant for camera-frame dynamics."""

    def __init__(self, params: QuadParams | None = None) -> None:
        """Initialize quad plant with optional parameters."""
        self.params = params or QuadParams()
        self._R_bc = Rotation.from_euler("xyz", self.params.cam_rpy_body_rad).as_matrix()
        self._t_bc = np.asarray(self.params.cam_offset_body_m, dtype=float)

    def _desired_tilt(self, x: np.ndarray, u: np.ndarray) -> tuple[float, float]:
        """Compute desired (roll, pitch) in body frame from world horizontal accel command."""
        p = self.params
        ax_w = (u[0] - x[QVX]) / p.vel_xy_time_constant_s - p.drag_xy * x[QVX]
        ay_w = (u[1] - x[QVY]) / p.vel_xy_time_constant_s - p.drag_xy * x[QVY]

        cy, sy = np.cos(x[QYAW]), np.sin(x[QYAW])
        ax_b = cy * ax_w + sy * ay_w
        ay_b = -sy * ax_w + cy * ay_w

        # Small-angle thrust-vectoring mapping (ENU/FLU: +pitch tilts nose down -> +ax_b)
        pitch_des = np.clip(ax_b / G, -p.max_tilt_rad, p.max_tilt_rad)
        roll_des = np.clip(-ay_b / G, -p.max_tilt_rad, p.max_tilt_rad)
        return float(roll_des), float(pitch_des)

    def dynamics(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        """Compute continuous-time state derivative dx/dt."""
        p = self.params
        roll_des, pitch_des = self._desired_tilt(x, u)
        cy, sy = np.cos(x[QYAW]), np.sin(x[QYAW])

        # Actual horizontal accel driven by actual (lagged) tilt minus drag
        ax_b = G * np.tan(x[QPITCH])
        ay_b = -G * np.tan(x[QROLL])
        ax_w = cy * ax_b - sy * ay_b - p.drag_xy * x[QVX]
        ay_w = sy * ax_b + cy * ay_b - p.drag_xy * x[QVY]
        az_w = (u[2] - x[QVZ]) / p.vel_z_time_constant_s

        dx = np.zeros(QNX, dtype=float)
        dx[QPX : QPZ + 1] = x[QVX : QVZ + 1]
        dx[QVX], dx[QVY], dx[QVZ] = ax_w, ay_w, az_w
        dx[QROLL] = (roll_des - x[QROLL]) / p.att_time_constant_s
        dx[QPITCH] = (pitch_des - x[QPITCH]) / p.att_time_constant_s
        dx[QYAW] = u[3]
        return dx

    def step(self, x: np.ndarray, u: np.ndarray, dt: float) -> np.ndarray:
        """Advance state by dt using RK4 integration."""
        k1 = self.dynamics(x, u)
        k2 = self.dynamics(x + 0.5 * dt * k1, u)
        k3 = self.dynamics(x + 0.5 * dt * k2, u)
        k4 = self.dynamics(x + dt * k3, u)
        xn = x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        xn[QROLL : QYAW + 1] = wrap_pi(xn[QROLL : QYAW + 1])
        return xn

    def camera_pose(self, x: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return camera-to-world (R_wc, t_wc) from quad state."""
        R_wb = Rotation.from_euler("xyz", x[QROLL : QYAW + 1]).as_matrix()
        t_wb = x[QPX : QPZ + 1]
        return R_wb @ self._R_bc, t_wb + R_wb @ self._t_bc
