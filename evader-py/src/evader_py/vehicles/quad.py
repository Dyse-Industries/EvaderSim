"""Analytical quadrotor velocity/attitude plant for camera-frame dynamics."""

from __future__ import annotations

from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from scipy.integrate import solve_ivp
from scipy.spatial.transform import Rotation

from evader_py.estimation.description import bore_camera

G = 9.80665

# State indices: [px, py, pz, vx, vy, vz, roll, pitch, yaw]
QPX, QPY, QPZ, QVX, QVY, QVZ, QROLL, QPITCH, QYAW = range(9)
QNX = 9
QNU = 4  # [vx_cmd, vy_cmd, vz_cmd, yaw_rate_cmd]


def wrap_pi(angle: float | np.ndarray) -> float | np.ndarray:
    """Wrap angle(s) to [-pi, pi)."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


@dataclass(frozen=True)
class QuadParams:
    """Quad plant parameters: velocity lag, drag, and tilt cap."""

    vel_xy_time_constant_s: float = 0.6
    vel_z_time_constant_s: float = 0.5
    att_time_constant_s: float = 0.15
    drag_xy: float = 0.25  # 1/s linear drag
    max_tilt_rad: float = 0.35  # ~20 deg tilt cap
    max_speed_xy_mps: float = 8.0
    max_speed_z_mps: float = 3.0
    nav_pos_std_m: float = 0.15  # EKF/GPS navigation error (for sim noise)
    nav_att_std_rad: float = 0.015  # IMU attitude error (for sim noise / R)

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
        """Initialize quad plant with optional parameters. The camera mount is ``bore_camera``'s."""
        self.params = params or QuadParams()
        bore = bore_camera()
        self._R_bc = np.asarray(bore.rotation_body_from_optical, dtype=float)
        self._t_bc = np.asarray(bore.position_body_m, dtype=float)

    def _desired_tilt(self, x: np.ndarray, u: np.ndarray) -> tuple[float, float]:
        """Compute desired (roll, pitch) in body frame from world horizontal accel command."""
        p = self.params
        ax_w = (u[0] - x[QVX]) / p.vel_xy_time_constant_s
        ay_w = (u[1] - x[QVY]) / p.vel_xy_time_constant_s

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
        """Advance state by dt with ``solve_ivp``. The command is held constant over the step."""
        sol = solve_ivp(
            fun=lambda _t, y: self.dynamics(y, u),
            t_span=(0.0, float(dt)),
            y0=np.asarray(x, dtype=float),
            method="RK45",
            rtol=1e-8,
            atol=1e-10,
            t_eval=(float(dt),),
        )
        if not sol.success:
            raise RuntimeError(sol.message)
        xn = sol.y[:, -1].copy()
        xn[QROLL : QYAW + 1] = wrap_pi(xn[QROLL : QYAW + 1])
        return xn

    def camera_pose(self, x: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return camera-to-world (R_wc, t_wc) from quad state."""
        R_wb = Rotation.from_euler("xyz", x[QROLL : QYAW + 1]).as_matrix()
        t_wb = x[QPX : QPZ + 1]
        return R_wb @ self._R_bc, t_wb + R_wb @ self._t_bc
