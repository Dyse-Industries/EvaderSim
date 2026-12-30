"""Vehicle-, measurement-, and terrain-independent extended Kalman filter.

Terrain interaction lives inside the ``ProcessModel`` (for example ``VelocityBody``
takes an optional ``surface`` matching the pluggable terrain interface used by
``TerrainRover``). ``EvaderEstimator`` only propagates and updates through the
``ProcessModel`` and ``MeasurementModel`` protocols.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Protocol

import numpy as np
from scipy.linalg import expm

# State indices for VelocityBody: [px, py, pz, roll, pitch, yaw, vx, vy, wz]
IX, IY, IZ, IROLL, IPITCH, IYAW, IVX, IVY, IWZ = range(9)
VELOCITY_BODY_NX = 9
VELOCITY_BODY_NU = 3
ANGLE_IDX = (IROLL, IPITCH, IYAW)


class TerrainSurface(Protocol):
    """Minimal pluggable terrain surface interface injected into process models."""

    def height_fn(self, x: float | np.ndarray, y: float | np.ndarray) -> float | np.ndarray:
        """Return surface elevation ``z`` (m) at ENU world coordinates ``(x, y)`` (m).

        Accepts scalars or broadcastable arrays and returns a matching shape.
        """
        ...


class ProcessModel(Protocol):
    """Interface any vehicle process model exposes to ``EvaderEstimator``."""

    nx: int
    nu: int
    angle_indices: tuple[int, ...]

    def dynamics(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        """Return continuous-time state derivative ``dx/dt = f(x, u)``, shape ``(nx,)``."""
        ...

    def jacobian(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        """Return continuous-time state Jacobian ``df/dx`` at ``(x, u)``, shape ``(nx, nx)``."""
        ...

    def constrain_state(self, x: np.ndarray) -> np.ndarray:
        """Return a constrained copy of ``x`` with angle wrapping, bounds, and surface projection."""
        ...

    def pose_from_state(self, x: np.ndarray) -> np.ndarray:
        """Extract 6DoF pose ``[px, py, pz, roll, pitch, yaw]``, shape ``(6,)``, from ``x``."""
        ...

    def state_from_pose(self, pose6: np.ndarray, x_prev: np.ndarray | None = None) -> np.ndarray:
        """Construct a state vector ``(nx,)`` from a 6DoF pose, optionally keeping prior velocities."""
        ...


class MeasurementModel(Protocol):
    """Interface any sensor measurement exposes to ``EvaderEstimator.update``.

    Attributes:
        z: Measurement vector, shape ``(m,)``.
        R: Measurement covariance matrix, shape ``(m, m)``, symmetric positive-definite.
        nis_gate: Chi-squared NIS acceptance threshold, or ``None`` to disable gating.
    """

    z: np.ndarray
    R: np.ndarray
    nis_gate: float | None

    def h(self, x: np.ndarray) -> np.ndarray:
        """Compute predicted measurement ``z_hat``, shape ``(m,)``, at state ``x``."""
        ...

    def H(self, x: np.ndarray) -> np.ndarray:
        """Compute measurement Jacobian ``dh/dx`` at ``x``, shape ``(m, nx)``."""
        ...

    def residual(self, z: np.ndarray, z_hat: np.ndarray) -> np.ndarray:
        """Return innovation ``z - z_hat``, shape ``(m,)``, with any required angle wrapping."""
        ...


@dataclass(frozen=True)
class VelocityBodyParams:
    """Parameters for the generic 9-DoF velocity-controlled rigid body."""

    speed_time_constant_s: float = 0.25
    yaw_rate_time_constant_s: float = 0.15
    max_speed_mps: float = 10.0
    max_yaw_rate_rad_s: float = 4.0
    surface_height_offset_m: float = 0.0
    surface_eps_m: float = 0.05


class VelocityBody:
    """Generic 9-DoF velocity-controlled rigid body with optional terrain surface.

    State: ``[px, py, pz, roll, pitch, yaw, vx, vy, wz]`` (ENU map frame, FLU body frame).
    Input: ``[vx_cmd, vy_cmd, wz_cmd]`` in the body frame.
    """

    nx: int = VELOCITY_BODY_NX
    nu: int = VELOCITY_BODY_NU
    angle_indices: tuple[int, ...] = ANGLE_IDX

    def __init__(
        self,
        params: VelocityBodyParams | None = None,
        surface: TerrainSurface | None = None,
    ) -> None:
        """Initialize the velocity-controlled rigid-body model."""
        self.params = params or VelocityBodyParams()
        self.surface = surface

    def _surface_z(self, px: float, py: float) -> float:
        if self.surface is None:
            return 0.0
        return float(self.surface.height_fn(px, py)) + self.params.surface_height_offset_m

    def _surface_slope(self, px: float, py: float) -> tuple[float, float]:
        if self.surface is None:
            return 0.0, 0.0
        eps = self.params.surface_eps_m
        z_xp = float(self.surface.height_fn(px + eps, py))
        z_xm = float(self.surface.height_fn(px - eps, py))
        z_yp = float(self.surface.height_fn(px, py + eps))
        z_ym = float(self.surface.height_fn(px, py - eps))
        return (z_xp - z_xm) / (2.0 * eps), (z_yp - z_ym) / (2.0 * eps)

    def clip_input(self, u: np.ndarray) -> np.ndarray:
        """Clamp body velocity commands to configured limits."""
        p = self.params
        u_arr = np.asarray(u, dtype=float)
        vx = float(np.clip(u_arr[0], -p.max_speed_mps, p.max_speed_mps))
        vy = float(np.clip(u_arr[1], -p.max_speed_mps, p.max_speed_mps))
        wz = float(np.clip(u_arr[2], -p.max_yaw_rate_rad_s, p.max_yaw_rate_rad_s))
        return np.array([vx, vy, wz], dtype=float)

    def dynamics(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        """Continuous-time dynamics ``dx/dt = f(x, u)`` using ZYX Euler angles (rad) and SI units.

        Special cases:
            * ``speed_time_constant_s <= 0`` holds ``vx, vy`` constant (derivative 0).
            * ``yaw_rate_time_constant_s <= 0`` holds ``wz`` constant (derivative 0).
            * When ``surface`` is ``None``, ``pz`` evolves from ``R_WB * [vx, vy, 0]``;
              otherwise from the finite-difference terrain slope ``dz/dx * vx_w + dz/dy * vy_w``.
        """
        p = self.params
        u_c = self.clip_input(u)
        roll, pitch, yaw = float(x[IROLL]), float(x[IPITCH]), float(x[IYAW])
        vx, vy, wz = float(x[IVX]), float(x[IVY]), float(x[IWZ])

        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)

        # First two columns of R_WB (ZYX Euler) times [vx, vy, 0]
        r00 = cy * cp
        r01 = cy * sp * sr - sy * cr
        r10 = sy * cp
        r11 = sy * sp * sr + cy * cr
        r20 = -sp
        r21 = cp * sr

        dx = np.zeros(self.nx, dtype=float)
        dx[IX] = r00 * vx + r01 * vy
        dx[IY] = r10 * vx + r11 * vy
        if self.surface is not None:
            dzdx, dzdy = self._surface_slope(float(x[IX]), float(x[IY]))
            dx[IZ] = dzdx * dx[IX] + dzdy * dx[IY]
        else:
            dx[IZ] = r20 * vx + r21 * vy
        dx[IYAW] = wz
        if p.speed_time_constant_s > 0.0:
            dx[IVX] = (u_c[0] - vx) / p.speed_time_constant_s
            dx[IVY] = (u_c[1] - vy) / p.speed_time_constant_s
        if p.yaw_rate_time_constant_s > 0.0:
            dx[IWZ] = (u_c[2] - wz) / p.yaw_rate_time_constant_s
        return dx

    def jacobian(self, x: np.ndarray, u: np.ndarray, eps: float = 1e-6) -> np.ndarray:
        """Numerical continuous-time Jacobian ``df/dx`` of shape ``(nx, nx)`` via central differences.

        Evaluates ``dynamics`` ``2 * nx`` times (18 calls for ``VelocityBody``); when ``surface``
        is set, each call also performs 4 finite-difference ``height_fn`` queries.
        """
        J = np.zeros((self.nx, self.nx), dtype=float)
        x_base = np.asarray(x, dtype=float)
        for i in range(self.nx):
            dx = np.zeros(self.nx, dtype=float)
            dx[i] = eps
            fp = self.dynamics(x_base + dx, u)
            fm = self.dynamics(x_base - dx, u)
            J[:, i] = (fp - fm) / (2.0 * eps)
        return J

    def constrain_state(self, x: np.ndarray) -> np.ndarray:
        """Return a copy of ``x`` with angles wrapped to ``(-pi, pi]``, velocities clamped, and Z projected.

        When ``surface`` is set, ``pz`` is overwritten with
        ``surface.height_fn(px, py) + surface_height_offset_m``.
        """
        out = np.asarray(x, dtype=float).copy()
        for idx in self.angle_indices:
            out[idx] = math.remainder(float(out[idx]), math.tau)
        p = self.params
        out[IVX] = float(np.clip(out[IVX], -p.max_speed_mps, p.max_speed_mps))
        out[IVY] = float(np.clip(out[IVY], -p.max_speed_mps, p.max_speed_mps))
        out[IWZ] = float(np.clip(out[IWZ], -p.max_yaw_rate_rad_s, p.max_yaw_rate_rad_s))
        if self.surface is not None:
            out[IZ] = self._surface_z(float(out[IX]), float(out[IY]))
        return out

    def pose_from_state(self, x: np.ndarray) -> np.ndarray:
        """Return ``[px, py, pz, roll, pitch, yaw]``."""
        return np.asarray(x[:6], dtype=float).copy()

    def state_from_pose(self, pose6: np.ndarray, x_prev: np.ndarray | None = None) -> np.ndarray:
        """Build a 9-DoF state from a ``(6,)`` pose, preserving ``x_prev[6:9]`` velocities if given."""
        x = np.zeros(self.nx, dtype=float)
        x[:6] = np.asarray(pose6, dtype=float)
        if x_prev is not None:
            x[6:] = np.asarray(x_prev[6:9], dtype=float)
        return self.constrain_state(x)


class Pose6Measurement:
    """6DoF pose measurement ``[px, py, pz, roll, pitch, yaw]`` for any model with pose in ``x[:6]``."""

    def __init__(
        self,
        z_pose6: np.ndarray,
        R: np.ndarray,
        nis_gate: float | None = None,
        *,
        nx: int = VELOCITY_BODY_NX,
    ) -> None:
        """Initialize a 6DoF pose measurement and its linear Jacobian.

        Args:
            z_pose6: Measured pose ``[px, py, pz, roll, pitch, yaw]``, shape ``(6,)``.
            R: Measurement covariance matrix, shape ``(6, 6)``.
            nis_gate: Chi-squared acceptance threshold, or ``None`` to disable gating.
            nx: Full state vector dimension (must be ``>= 6``).
        """
        self.z = np.asarray(z_pose6, dtype=float)
        self.R = np.asarray(R, dtype=float)
        self.nis_gate = nis_gate
        self._H = np.hstack([np.eye(6, dtype=float), np.zeros((6, nx - 6), dtype=float)])

    def h(self, x: np.ndarray) -> np.ndarray:
        """Return the pose slice ``x[:6]``."""
        return np.asarray(x[:6], dtype=float)

    def H(self, x: np.ndarray) -> np.ndarray:
        """Return the constant measurement Jacobian."""
        return self._H

    def residual(self, z: np.ndarray, z_hat: np.ndarray) -> np.ndarray:
        """Compute the angle-wrapped pose innovation."""
        innov = np.asarray(z, dtype=float) - np.asarray(z_hat, dtype=float)
        innov[3] = math.remainder(float(innov[3]), math.tau)
        innov[4] = math.remainder(float(innov[4]), math.tau)
        innov[5] = math.remainder(float(innov[5]), math.tau)
        return innov


def _rk4_step(model: ProcessModel, x: np.ndarray, u: np.ndarray, h: float) -> np.ndarray:
    k1 = model.dynamics(x, u)
    k2 = model.dynamics(x + 0.5 * h * k1, u)
    k3 = model.dynamics(x + 0.5 * h * k2, u)
    k4 = model.dynamics(x + h * k3, u)
    return model.constrain_state(x + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4))


class EvaderEstimator:
    """Vehicle-, measurement-, and terrain-independent Joseph-form EKF."""

    def __init__(
        self,
        model: ProcessModel,
        Q_rate: np.ndarray,
        P0: np.ndarray,
    ) -> None:
        """Initialize the EKF with process model, continuous-time noise rate, and initial covariance.

        Args:
            model: Vehicle process model defining ``nx``, ``nu``, and dynamics.
            Q_rate: Continuous-time process noise rate matrix, shape ``(nx, nx)``, scaled by
                substep duration ``h`` during propagation.
            P0: Default initial covariance matrix, shape ``(nx, nx)``.
        """
        self.model = model
        self._Q_rate = np.asarray(Q_rate, dtype=float)
        self._P0 = np.asarray(P0, dtype=float)
        self._eye = np.eye(model.nx, dtype=float)
        self.x: np.ndarray | None = None
        self.P: np.ndarray | None = None

    def reset(self, x0: np.ndarray, P0: np.ndarray | None = None) -> None:
        """Initialize or reseed state mean (constrained) and covariance.

        If ``P0`` is ``None``, copies the default ``P0`` supplied at construction.
        """
        self.x = self.model.constrain_state(np.asarray(x0, dtype=float))
        self.P = (self._P0 if P0 is None else np.asarray(P0, dtype=float)).copy()

    def predict(self, u: np.ndarray, dt: float, max_substep_s: float = 0.05) -> None:
        """Propagate state and covariance forward by ``dt`` (s) under held command ``u``.

        Raises:
            RuntimeError: If called before :meth:`reset`.
        """
        if self.x is None or self.P is None:
            raise RuntimeError("EvaderEstimator.predict called before reset")
        self.x, self.P = self.propagate(self.x, self.P, u, dt, max_substep_s)

    def propagate(
        self,
        x: np.ndarray,
        P: np.ndarray,
        u: np.ndarray,
        dt: float,
        max_substep_s: float = 0.05,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Return ``(x, P)`` propagated by ``dt`` (s) under held command ``u`` without mutating self.

        If ``dt <= 0.0``, returns ``(x, P)`` directly without copying. Splits ``dt`` into
        ``max(1, ceil(dt / max_substep_s))`` substeps; each substep computes an ``(nx, nx)``
        matrix exponential (``scipy.linalg.expm``) plus an RK4 step and finite-difference Jacobian.
        """
        if dt <= 0.0:
            return x, P
        n_sub = max(1, math.ceil(float(dt) / max_substep_s))
        h = float(dt) / n_sub
        Q_h = self._Q_rate * h
        x_cur = np.asarray(x, dtype=float)
        P_cur = np.asarray(P, dtype=float)
        for _ in range(n_sub):
            F = expm(self.model.jacobian(x_cur, u) * h)
            x_cur = _rk4_step(self.model, x_cur, u, h)
            P_cur = F @ P_cur @ F.T + Q_h
        return x_cur, 0.5 * (P_cur + P_cur.T)

    def update(self, meas: MeasurementModel) -> tuple[float, bool, np.ndarray]:
        """Apply a generic Joseph-form measurement update.

        Returns ``(nis, accepted, innovation)``. When ``meas.nis_gate`` is set, rejects
        updates where ``not (nis <= meas.nis_gate)`` (including ``NaN``), leaving ``x`` and
        ``P`` unchanged.

        Raises:
            RuntimeError: If called before :meth:`reset`.
            np.linalg.LinAlgError: If innovation covariance ``S = H P H^T + R`` is singular.
        """
        if self.x is None or self.P is None:
            raise RuntimeError("EvaderEstimator.update called before reset")
        z_hat = meas.h(self.x)
        H = meas.H(self.x)
        innov = meas.residual(meas.z, z_hat)
        R = np.asarray(meas.R, dtype=float)
        S = H @ self.P @ H.T + R
        S_inv = np.linalg.inv(S)
        nis = float(innov @ S_inv @ innov)
        if meas.nis_gate is not None and not nis <= meas.nis_gate:
            return nis, False, innov

        K = self.P @ H.T @ S_inv
        self.x = self.model.constrain_state(self.x + K @ innov)
        I_KH = self._eye - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return nis, True, innov
