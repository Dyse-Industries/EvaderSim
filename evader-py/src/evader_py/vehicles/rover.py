"""Analytical rover model and command delay."""

from __future__ import annotations

from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm

from evader_py.json_params import JsonParams

G = 9.80665
MAX_TAN_STEER_RAD = 1.2  # < pi/2 mechanical bound to prevent tan(steer) pole in ODE

# State indices: [px, py, pz, roll, pitch, yaw, v, steer_rad]
IX, IY, IZ, IROLL, IPITCH, IYAW, IV, ISTEER = range(8)
NX = 8
NU = 2  # [steer_stick, throttle_stick] in [-1, 1]


def wrap_pi(angle: float | np.ndarray) -> float | np.ndarray:
    """Wrap angle(s) to [-pi, pi)."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


@dataclass(frozen=True)
class RoverParams(JsonParams):
    """Mechanical and lumped behavioral parameters for the analytical rover model."""

    wheelbase_m: float = 0.32
    track_m: float = 0.25
    beacon_height_m: float = 0.13
    max_steer_rad: float = 0.2044
    steer_time_constant_s: float = 0.0523
    top_speed_mps: float = 2.2611
    speed_time_constant_s: float = 0.7918
    reverse: bool = True

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> RoverParams:
        """Load known fields from a dict, ignoring extra keys (e.g. from a shared vehicle YAML)."""
        valid = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in data.items() if k in valid})

    @classmethod
    def from_yaml(cls, path: str | Path, section: str | None = None) -> RoverParams:
        """Load params from a YAML file, optionally under a nested top-level key."""
        import yaml

        with Path.open(path, encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}
        if section is not None:
            raw = raw[section]
        return cls.from_dict(raw)


class Rover:
    """
    Fast 3D analytical bicycle model with first-order actuator/speed dynamics
    and analytical Jacobians for EKF prediction and guidance.

    Conventions:
      - State x = [px, py, pz, roll, pitch, yaw, v, steer_rad]
      - Input u = [steer_stick, throttle_stick] in [-1, 1]
      - pitch > 0 is nose up (so dz/dt = +v*sin(pitch) and gravity opposes v by -g*sin(pitch))
    """

    def __init__(self, params: RoverParams | None = None) -> None:
        """Initialize the rover model with default parameters or a custom configuration."""
        self.params = params or RoverParams()

    def clip_input(self, u: np.ndarray) -> np.ndarray:
        """Clamp RC stick commands to valid actuator bounds."""
        p = self.params
        steer = np.clip(u[0], -1.0, 1.0)
        throttle = np.clip(u[1], -1.0 if p.reverse else 0.0, 1.0)
        return np.array([steer, throttle], dtype=float)

    def dynamics(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        """Continuous-time dynamics dx/dt = f(x, u)."""
        p = self.params
        u_c = self.clip_input(u)

        pitch = x[IPITCH]
        yaw = x[IYAW]
        v = x[IV]
        steer = x[ISTEER]
        steer_eff = float(np.clip(steer, -MAX_TAN_STEER_RAD, MAX_TAN_STEER_RAD))

        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw), np.sin(yaw)

        dx = np.zeros(NX, dtype=float)
        dx[IX] = v * cp * cy
        dx[IY] = v * cp * sy
        dx[IZ] = v * sp
        # roll, pitch: zero nominal rate (random walk in EKF, corrected by pose/slope)
        dx[IYAW] = v * np.tan(steer_eff) / p.wheelbase_m
        dx[IV] = (p.top_speed_mps * u_c[1] - v) / p.speed_time_constant_s - G * sp
        dx[ISTEER] = (p.max_steer_rad * u_c[0] - steer) / p.steer_time_constant_s
        return dx

    def step(self, x: np.ndarray, u: np.ndarray, dt: float) -> np.ndarray:
        """Propagate state forward by dt. The command is held constant over the step."""
        u_c = self.clip_input(u)
        sol = solve_ivp(
            fun=lambda _t, y: self.dynamics(y, u_c),
            t_span=(0.0, float(dt)),
            y0=np.asarray(x, dtype=float),
            method="RK45",
            rtol=1e-8,
            atol=1e-10,
            t_eval=(float(dt),),
        )
        if not sol.success:
            raise RuntimeError(sol.message)
        x_next = sol.y[:, -1].copy()
        x_next[IROLL] = wrap_pi(x_next[IROLL])
        x_next[IPITCH] = wrap_pi(x_next[IPITCH])
        x_next[IYAW] = wrap_pi(x_next[IYAW])
        return x_next

    def continuous_jacobians(self, x: np.ndarray, u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Analytical continuous-time Jacobians A = df/dx (8x8) and B = df/du (8x2)."""
        p = self.params
        pitch = x[IPITCH]
        yaw = x[IYAW]
        v = x[IV]
        steer = float(np.clip(x[ISTEER], -MAX_TAN_STEER_RAD, MAX_TAN_STEER_RAD))

        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw), np.sin(yaw)
        cs = np.cos(steer)

        A = np.zeros((NX, NX), dtype=float)
        # d(px_dot)/d(.)
        A[IX, IPITCH] = -v * sp * cy
        A[IX, IYAW] = -v * cp * sy
        A[IX, IV] = cp * cy
        # d(py_dot)/d(.)
        A[IY, IPITCH] = -v * sp * sy
        A[IY, IYAW] = v * cp * cy
        A[IY, IV] = cp * sy
        # d(pz_dot)/d(.)
        A[IZ, IPITCH] = v * cp
        A[IZ, IV] = sp
        # d(yaw_dot)/d(.)
        A[IYAW, IV] = np.tan(steer) / p.wheelbase_m
        A[IYAW, ISTEER] = v / (p.wheelbase_m * cs * cs)
        # d(v_dot)/d(.)
        A[IV, IPITCH] = -G * cp
        A[IV, IV] = -1.0 / p.speed_time_constant_s
        # d(steer_dot)/d(.)
        A[ISTEER, ISTEER] = -1.0 / p.steer_time_constant_s

        B = np.zeros((NX, NU), dtype=float)
        B[IV, 1] = p.top_speed_mps / p.speed_time_constant_s
        B[ISTEER, 0] = p.max_steer_rad / p.steer_time_constant_s

        return A, B

    def linearize(self, x: np.ndarray, u: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
        """
        Discrete-time Jacobians F = d(x_next)/dx and G = d(x_next)/du
        using exact block matrix exponential discretization (stable for all dt > 0).
        """
        A, B = self.continuous_jacobians(x, u)
        aug = np.zeros((NX + NU, NX + NU), dtype=float)
        aug[:NX, :NX] = A * float(dt)
        aug[:NX, NX:] = B * float(dt)
        em = expm(aug)
        return em[:NX, :NX], em[:NX, NX:]


class CommandSlew:
    """Per-step stick rate limit. Rover's lags still smooth speed and steer."""

    def __init__(self, rate_per_s: float, dt: float) -> None:
        """Initialize the command slew limiter with a rate limit and the step time."""
        self._step = np.inf if rate_per_s <= 0.0 else rate_per_s * dt
        self._u = np.zeros(NU, dtype=float)

    def push(self, u: np.ndarray) -> np.ndarray:
        """Clamp per-step stick change and return the slewed command."""
        target = np.asarray(u, dtype=float)
        self._u = self._u + np.clip(target - self._u, -self._step, self._step)
        return self._u.copy()
