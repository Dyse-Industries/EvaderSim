"""Analytical rover model and command delay."""

from __future__ import annotations

import json
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm

from evader_py.estimation.description import DEFAULT_ROVER_MODEL, model_param_path
from evader_py.json_params import JsonParams

G = 9.80665
MAX_TAN_STEER_RAD = 1.2  # < pi/2 mechanical bound to prevent tan(steer) pole in ODE
STEER_BLEND_SPEED_MPS = 0.1  # smooth transition width around v = 0 for forward/reverse steer gain
STEER_BLEND_STICK = 0.05  # smooth transition width around u = 0 for left/right steer gain

# State indices: [px, py, pz, roll, pitch, yaw, v, steer_rad, u_v_lag]
IX, IY, IZ, IROLL, IPITCH, IYAW, IV, ISTEER, IV_LAG = range(9)
NX = 9
NU = 2  # [steer_stick, throttle_stick] in [-1, 1]

_DEFAULTS = json.loads(model_param_path(DEFAULT_ROVER_MODEL).read_text(encoding="utf-8"))


def wrap_pi(angle: float | np.ndarray) -> float | np.ndarray:
    """Wrap angle(s) to [-pi, pi)."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def smooth_deadzone(u: float, deadzone: float) -> tuple[float, float]:
    """Smooth C-infinity stick deadzone mapping [-1, 1] -> [-1, 1] with exact derivative."""
    if deadzone <= 0.0:
        return u, 1.0
    d = min(deadzone, 0.9)
    inv_norm = 1.0 / (1.0 - d * float(np.tanh(1.0 / d)))
    th = float(np.tanh(u / d))
    val = (u - d * th) * inv_norm
    deriv = (th * th) * inv_norm
    return val, deriv


def smooth_saturate(raw: float, limit: float) -> tuple[float, float]:
    """Smooth symmetric saturation ``limit * tanh(raw / limit)`` with exact derivative."""
    if limit <= 0.0:
        return raw, 1.0
    th = float(np.tanh(raw / limit))
    return limit * th, 1.0 - th * th


def smooth_steer_gain_quad(
    v: float,
    u: float,
    g_fl: float,
    g_fr: float,
    g_rl: float,
    g_rr: float,
) -> tuple[float, float, float]:
    """Smoothly blend 4-quadrant steer gains (fwd/rev x left/right); returns ``(g, dg/dv, dg/du)``."""
    if g_fl == g_fr == g_rl == g_rr:
        return g_fl, 0.0, 0.0
    th_v = float(np.tanh(v / STEER_BLEND_SPEED_MPS))
    th_u = float(np.tanh(u / STEER_BLEND_STICK))
    av = 0.5 * (1.0 + th_v)
    au = 0.5 * (1.0 + th_u)
    dav_dv = 0.5 * (1.0 - th_v * th_v) / STEER_BLEND_SPEED_MPS
    dau_du = 0.5 * (1.0 - th_u * th_u) / STEER_BLEND_STICK

    g_fwd = g_fr + au * (g_fl - g_fr)
    g_rev = g_rr + au * (g_rl - g_rr)
    g = g_rev + av * (g_fwd - g_rev)

    dg_dv = dav_dv * (g_fwd - g_rev)
    dg_du = dau_du * (av * (g_fl - g_fr) + (1.0 - av) * (g_rl - g_rr))
    return g, dg_dv, dg_du


@dataclass(frozen=True)
class RoverParams(JsonParams):
    """Mechanical and lumped behavioral parameters for the analytical rover model.

    The defaults are the values in ``assets/params/rover.json``.
    """

    wheelbase_m: float = _DEFAULTS["wheelbase_m"]
    track_m: float = _DEFAULTS["track_m"]
    beacon_height_m: float = _DEFAULTS["beacon_height_m"]
    max_steer_rad: float = _DEFAULTS["max_steer_rad"]
    steer_gain_fwd_left: float = _DEFAULTS["steer_gain_fwd_left"]
    steer_gain_fwd_right: float = _DEFAULTS["steer_gain_fwd_right"]
    steer_gain_rev_left: float = _DEFAULTS["steer_gain_rev_left"]
    steer_gain_rev_right: float = _DEFAULTS["steer_gain_rev_right"]
    steer_time_constant_s: float = _DEFAULTS["steer_time_constant_s"]
    top_speed_mps: float = _DEFAULTS["top_speed_mps"]
    speed_time_constant_s: float = _DEFAULTS["speed_time_constant_s"]
    reverse: bool = _DEFAULTS["reverse"]
    speed_delay_s: float = _DEFAULTS["speed_delay_s"]
    max_accel_mps2: float = _DEFAULTS["max_accel_mps2"]
    steer_rate_max_rad_s: float = _DEFAULTS["steer_rate_max_rad_s"]
    steer_deadzone: float = _DEFAULTS["steer_deadzone"]

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> RoverParams:
        """Load known fields from a dict, ignoring extra keys (e.g. from a shared vehicle YAML)."""
        valid = {f.name for f in fields(cls)}
        kw = {k: v for k, v in data.items() if k in valid}
        if "steer_gain" in data:
            kw.setdefault("steer_gain_fwd_left", data["steer_gain"])
            kw.setdefault("steer_gain_fwd_right", data["steer_gain"])
        if "reverse_steer_gain" in data:
            kw.setdefault("steer_gain_rev_left", data["reverse_steer_gain"])
            kw.setdefault("steer_gain_rev_right", data["reverse_steer_gain"])
        return cls(**kw)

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
        v_lag = x[IV_LAG]
        steer_eff = float(np.clip(steer, -MAX_TAN_STEER_RAD, MAX_TAN_STEER_RAD))

        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw), np.sin(yaw)

        u_steer_eff, _ = smooth_deadzone(float(u_c[0]), p.steer_deadzone)
        u_v_eff = float(v_lag) if p.speed_delay_s > 0.0 else float(u_c[1])
        a_raw = (p.top_speed_mps * u_v_eff - float(v)) / p.speed_time_constant_s
        a_drive, _ = smooth_saturate(a_raw, p.max_accel_mps2)
        g_steer, _, _ = smooth_steer_gain_quad(
            float(v),
            u_steer_eff,
            p.steer_gain_fwd_left,
            p.steer_gain_fwd_right,
            p.steer_gain_rev_left,
            p.steer_gain_rev_right,
        )
        s_raw = (p.max_steer_rad * g_steer * u_steer_eff - float(steer)) / p.steer_time_constant_s
        s_dot, _ = smooth_saturate(s_raw, p.steer_rate_max_rad_s)

        dx = np.zeros(NX, dtype=float)
        dx[IX] = v * cp * cy
        dx[IY] = v * cp * sy
        dx[IZ] = v * sp
        # roll, pitch: zero nominal rate (random walk in EKF, corrected by pose/slope)
        dx[IYAW] = v * np.tan(steer_eff) / p.wheelbase_m
        dx[IV] = a_drive - G * sp
        dx[ISTEER] = s_dot
        if p.speed_delay_s > 0.0:
            dx[IV_LAG] = (float(u_c[1]) - float(v_lag)) / p.speed_delay_s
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
        """Analytical continuous-time Jacobians A = df/dx (9x9) and B = df/du (9x2)."""
        p = self.params
        u_c = self.clip_input(u)
        pitch = x[IPITCH]
        yaw = x[IYAW]
        v = x[IV]
        steer = float(np.clip(x[ISTEER], -MAX_TAN_STEER_RAD, MAX_TAN_STEER_RAD))
        v_lag = x[IV_LAG]

        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw), np.sin(yaw)
        cs = np.cos(steer)

        u_steer_eff, d_dz = smooth_deadzone(float(u_c[0]), p.steer_deadzone)
        u_v_eff = float(v_lag) if p.speed_delay_s > 0.0 else float(u_c[1])
        a_raw = (p.top_speed_mps * u_v_eff - float(v)) / p.speed_time_constant_s
        _, s_a = smooth_saturate(a_raw, p.max_accel_mps2)
        g_steer, dg_dv, dg_du = smooth_steer_gain_quad(
            float(v),
            u_steer_eff,
            p.steer_gain_fwd_left,
            p.steer_gain_fwd_right,
            p.steer_gain_rev_left,
            p.steer_gain_rev_right,
        )
        s_raw = (
            p.max_steer_rad * g_steer * u_steer_eff - float(x[ISTEER])
        ) / p.steer_time_constant_s
        _, s_d = smooth_saturate(s_raw, p.steer_rate_max_rad_s)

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
        A[IV, IV] = -s_a / p.speed_time_constant_s
        # d(steer_dot)/d(.)
        A[ISTEER, IV] = (s_d * p.max_steer_rad * dg_dv * u_steer_eff) / p.steer_time_constant_s
        A[ISTEER, ISTEER] = -s_d / p.steer_time_constant_s

        B = np.zeros((NX, NU), dtype=float)
        B[ISTEER, 0] = (
            s_d * p.max_steer_rad * (g_steer + dg_du * u_steer_eff) / p.steer_time_constant_s
        ) * d_dz
        if p.speed_delay_s > 0.0:
            A[IV, IV_LAG] = s_a * p.top_speed_mps / p.speed_time_constant_s
            A[IV_LAG, IV_LAG] = -1.0 / p.speed_delay_s
            B[IV_LAG, 1] = 1.0 / p.speed_delay_s
        else:
            B[IV, 1] = s_a * p.top_speed_mps / p.speed_time_constant_s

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
