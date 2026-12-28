"""8-state extended Kalman filter over ``evader_py.vehicles.rover.Rover``."""

from __future__ import annotations

import math
from dataclasses import dataclass, fields
from typing import Any

import numpy as np
from scipy.stats import chi2

from evader_py.json_params import JsonParams
from evader_py.vehicles.rover import (
    IPITCH,
    IROLL,
    ISTEER,
    IV_LAG,
    IYAW,
    NX,
    Rover,
    wrap_pi,
)
from evader_py.vehicles.rover_dynamics import _rk4_step

ANGLE_IDX = (IROLL, IPITCH, IYAW)
H_POSE = np.hstack([np.eye(6, dtype=float), np.zeros((6, NX - 6), dtype=float)])
_EYE_NX = np.eye(NX, dtype=float)
_TWO_PI = 2.0 * math.pi


@dataclass(frozen=True)
class EkfNoiseParams(JsonParams):
    """Process and 6DoF PnP measurement noise standard deviations."""

    # Continuous-time process noise std per sqrt(s): [px, py, pz, roll, pitch, yaw, v, steer, u_v_lag]
    q_std_per_sqrt_s: tuple[float, ...] = (0.05, 0.05, 0.03, 0.03, 0.03, 0.08, 0.35, 0.08, 0.15)
    # 6DoF PnP pose measurement std: [px, py, pz, roll, pitch, yaw]
    r_pose_std: tuple[float, ...] = (0.12, 0.12, 0.20, 0.08, 0.08, 0.09)
    # Initial state std: [px, py, pz, roll, pitch, yaw, v, steer, u_v_lag]
    p0_std: tuple[float, ...] = (0.25, 0.25, 0.25, 0.10, 0.10, 0.20, 0.50, 0.10, 0.20)
    # 6-DoF chi2 outlier gate (None disables gating; chi2.ppf(0.99, 6) = 16.81)
    nis_gate: float | None = float(chi2.ppf(0.99, 6))

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> EkfNoiseParams:
        """Load known fields from a dict, padding legacy 8-state vectors to ``NX``."""
        valid = {f.name for f in fields(cls)}
        defaults = cls()
        kwargs: dict[str, Any] = {}
        for k, v in data.items():
            if k not in valid:
                continue
            if k in ("q_std_per_sqrt_s", "p0_std"):
                vals = tuple(float(x) for x in v)
                default_vec = getattr(defaults, k)
                if len(vals) < NX:
                    vals = vals + default_vec[len(vals) :]
                kwargs[k] = vals[:NX]
            elif k == "r_pose_std":
                kwargs[k] = tuple(float(x) for x in v)
            elif k == "nis_gate":
                kwargs[k] = None if v is None or float(v) <= 0.0 else float(v)
            else:
                kwargs[k] = v
        return cls(**kwargs)

    @property
    def Q_rate(self) -> np.ndarray:
        """Continuous-time process noise rate matrix (8x8)."""
        return np.diag(np.asarray(self.q_std_per_sqrt_s, dtype=float) ** 2)

    @property
    def R_pose(self) -> np.ndarray:
        """6DoF pose measurement noise covariance (6x6)."""
        return np.diag(np.asarray(self.r_pose_std, dtype=float) ** 2)

    @property
    def P0(self) -> np.ndarray:
        """Initial state covariance (8x8)."""
        return np.diag(np.asarray(self.p0_std, dtype=float) ** 2)


def _wrap_pi_scalar(a: float) -> float:
    return (a + math.pi) % _TWO_PI - math.pi


def _discrete_F(rover: Rover, x: np.ndarray, u: np.ndarray, dt: float) -> np.ndarray:
    """Fast 9x9 discrete state Jacobian ``expm(A * dt)`` via scaling-and-squaring."""
    A, _ = rover.continuous_jacobians(x, u)
    hA = A * (0.25 * dt)
    hA2 = hA @ hA
    M = _EYE_NX + hA + 0.5 * hA2 + (1.0 / 6.0) * (hA2 @ hA) + (1.0 / 24.0) * (hA2 @ hA2)
    M = M @ M
    return M @ M


class RoverEkf:
    """8-state EKF over ``evader_py.vehicles.rover.Rover`` with Joseph 6DoF pose updates."""

    def __init__(
        self,
        rover: Rover | None = None,
        noise: EkfNoiseParams | None = None,
        *,
        use_rk4: bool = False,
    ) -> None:
        """Initialize the filter. ``use_rk4=True`` avoids ``solve_ivp`` overhead in real-time loops."""
        self.rover = rover or Rover()
        self._noise = noise or EkfNoiseParams()
        self._Q_rate = self._noise.Q_rate
        self._R_pose = self._noise.R_pose
        self._P0 = self._noise.P0
        self.use_rk4 = bool(use_rk4)
        self.x: np.ndarray | None = None
        self.P: np.ndarray | None = None

    @property
    def noise(self) -> EkfNoiseParams:
        """Active process and measurement noise parameters."""
        return self._noise

    @noise.setter
    def noise(self, value: EkfNoiseParams) -> None:
        self._noise = value
        self._Q_rate = value.Q_rate
        self._R_pose = value.R_pose
        self._P0 = value.P0

    def reset(self, x0: np.ndarray, P0: np.ndarray | None = None) -> None:
        """Initialize or reseed state mean and covariance."""
        self.x = np.asarray(x0, dtype=float).copy()
        for idx in ANGLE_IDX:
            self.x[idx] = _wrap_pi_scalar(float(self.x[idx]))
        max_st = 1.5 * self.rover.params.max_steer_rad
        self.x[ISTEER] = max(-max_st, min(max_st, float(self.x[ISTEER])))
        min_v_lag = -1.0 if self.rover.params.reverse else 0.0
        self.x[IV_LAG] = max(min_v_lag, min(1.0, float(self.x[IV_LAG])))
        self.P = (self._P0 if P0 is None else np.asarray(P0, dtype=float)).copy()

    def predict(self, u: np.ndarray, dt: float, max_substep_s: float = 0.05) -> None:
        """Propagate state and covariance forward by ``dt`` under held command ``u``."""
        if self.x is None or self.P is None:
            raise RuntimeError("RoverEkf.predict called before reset")
        self.x, self.P = self.propagate(self.x, self.P, u, dt, max_substep_s)

    def propagate(
        self,
        x: np.ndarray,
        P: np.ndarray,
        u: np.ndarray,
        dt: float,
        max_substep_s: float = 0.05,
    ) -> tuple[np.ndarray, np.ndarray]:
        """``(x, P)`` propagated by ``dt`` under held command ``u``. The filter is unchanged."""
        if dt <= 0.0:
            return x, P
        n_sub = max(1, math.ceil(float(dt) / max_substep_s))
        h = float(dt) / n_sub
        Q_h = self._Q_rate * h
        for _ in range(n_sub):
            F = _discrete_F(self.rover, x, u, h)
            x = _rk4_step(self.rover, x, u, h) if self.use_rk4 else self.rover.step(x, u, h)
            P = F @ P @ F.T + Q_h
        return x, 0.5 * (P + P.T)

    def update_pose(
        self, z_pose6: np.ndarray, R: np.ndarray | None = None
    ) -> tuple[float, bool, np.ndarray]:
        """Apply 6DoF pose measurement ``[px, py, pz, roll, pitch, yaw]``.

        Returns ``(nis, accepted, innovation)``.
        """
        if self.x is None or self.P is None:
            raise RuntimeError("RoverEkf.update_pose called before initializing")
        R_mat = self._R_pose if R is None else np.asarray(R, dtype=float)
        innov = np.asarray(z_pose6, dtype=float) - self.x[:6]
        innov[3] = _wrap_pi_scalar(float(innov[3]))
        innov[4] = _wrap_pi_scalar(float(innov[4]))
        innov[5] = _wrap_pi_scalar(float(innov[5]))
        S = self.P[:6, :6] + R_mat
        S_inv = np.linalg.inv(S)
        nis = float(innov @ S_inv @ innov)
        if self._noise.nis_gate is not None and not nis <= self._noise.nis_gate:
            return nis, False, innov

        K = self.P[:, :6] @ S_inv
        self.x = self.x + K @ innov
        for idx in ANGLE_IDX:
            self.x[idx] = _wrap_pi_scalar(float(self.x[idx]))
        max_st = 1.5 * self.rover.params.max_steer_rad
        self.x[ISTEER] = max(-max_st, min(max_st, float(self.x[ISTEER])))
        min_v_lag = -1.0 if self.rover.params.reverse else 0.0
        self.x[IV_LAG] = max(min_v_lag, min(1.0, float(self.x[IV_LAG])))
        I_KH = _EYE_NX.copy()
        I_KH[:, :6] -= K
        self.P = I_KH @ self.P @ I_KH.T + K @ R_mat @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return nis, True, innov


class CorrectionFade:
    """Fades each pose correction into the output with time constant ``fade_s``.

    The output is the filter pose plus an offset that starts at the size of the
    correction and decays, so motion between corrections has no lag. The offset is a
    known error of the output, so its square is added to the covariance.
    ``fade_s`` 0 outputs the filter as is.
    """

    def __init__(self, fade_s: float) -> None:
        """Start with no offset."""
        if not math.isfinite(fade_s) or fade_s < 0.0:
            raise ValueError("fade_s must be finite and non-negative")
        self.fade_s = float(fade_s)
        self.offset = np.zeros(6, dtype=float)
        self._t_s: float | None = None

    def clear(self) -> None:
        """Drop the offset: the next output is the filter pose."""
        self.offset = np.zeros(6, dtype=float)

    def add(self, before: np.ndarray, after: np.ndarray) -> None:
        """Hide the correction from ``before`` to ``after``, two states at the same time."""
        if self.fade_s > 0.0:
            self.offset = self.offset + before[:6] - after[:6]
            for idx in ANGLE_IDX:
                self.offset[idx] = _wrap_pi_scalar(float(self.offset[idx]))

    def output(self, x: np.ndarray, P: np.ndarray, t_s: float) -> tuple[np.ndarray, np.ndarray]:
        """``(x, P)`` to publish at ``t_s``. The inputs are unchanged."""
        if self.fade_s <= 0.0:
            return x, P
        dt = 0.0 if self._t_s is None else max(0.0, t_s - self._t_s)
        self._t_s = t_s
        self.offset = self.offset * math.exp(-dt / self.fade_s)
        x, P = x.copy(), P.copy()
        x[:6] += self.offset
        for idx in ANGLE_IDX:
            x[idx] = _wrap_pi_scalar(float(x[idx]))
        P[:6, :6] += np.outer(self.offset, self.offset)
        return x, P


def state_error(x_est: np.ndarray, x_true: np.ndarray) -> np.ndarray:
    """Wrapped state error ``x_est - x_true``."""
    err = np.asarray(x_est, dtype=float) - np.asarray(x_true, dtype=float)
    for idx in ANGLE_IDX:
        err[idx] = float(wrap_pi(err[idx]))
    return err


def compute_nees(err: np.ndarray, P: np.ndarray, idx: tuple[int, ...] | slice) -> float:
    """Normalized estimation error squared on the selected state subset."""
    e = err[list(idx)] if isinstance(idx, tuple) else err[idx]
    P_sub = P[np.ix_(idx, idx)] if isinstance(idx, tuple) else P[idx, idx]
    return float(e @ np.linalg.inv(P_sub) @ e)
