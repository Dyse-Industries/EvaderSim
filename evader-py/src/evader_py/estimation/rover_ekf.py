"""8-state extended Kalman filter over ``evader_py.vehicles.rover.Rover``."""

from __future__ import annotations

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

ANGLE_IDX = (IROLL, IPITCH, IYAW)
H_POSE = np.hstack([np.eye(6, dtype=float), np.zeros((6, NX - 6), dtype=float)])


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


def _rk4_step(rover: Rover, x: np.ndarray, u: np.ndarray, dt: float) -> np.ndarray:
    """Fixed-step RK4 propagation for real-time prediction."""
    u_c = rover.clip_input(u)
    k1 = rover.dynamics(x, u_c)
    k2 = rover.dynamics(x + 0.5 * dt * k1, u_c)
    k3 = rover.dynamics(x + 0.5 * dt * k2, u_c)
    k4 = rover.dynamics(x + dt * k3, u_c)
    xn = x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
    for idx in ANGLE_IDX:
        xn[idx] = float(wrap_pi(xn[idx]))
    return xn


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
        self.noise = noise or EkfNoiseParams()
        self.use_rk4 = bool(use_rk4)
        self.x: np.ndarray | None = None
        self.P: np.ndarray | None = None

    def reset(self, x0: np.ndarray, P0: np.ndarray | None = None) -> None:
        """Initialize or reseed state mean and covariance."""
        self.x = np.asarray(x0, dtype=float).copy()
        for idx in ANGLE_IDX:
            self.x[idx] = float(wrap_pi(self.x[idx]))
        max_st = 1.5 * self.rover.params.max_steer_rad
        self.x[ISTEER] = float(np.clip(self.x[ISTEER], -max_st, max_st))
        min_v_lag = -1.0 if self.rover.params.reverse else 0.0
        self.x[IV_LAG] = float(np.clip(self.x[IV_LAG], min_v_lag, 1.0))
        self.P = (self.noise.P0 if P0 is None else np.asarray(P0, dtype=float)).copy()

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
        n_sub = max(1, int(np.ceil(float(dt) / max_substep_s)))
        h = float(dt) / n_sub
        Q_h = self.noise.Q_rate * h
        for _ in range(n_sub):
            F, _ = self.rover.linearize(x, u, h)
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
            raise RuntimeError("RoverEkf.update_pose called before reset")
        R_mat = self.noise.R_pose if R is None else np.asarray(R, dtype=float)
        innov = np.asarray(z_pose6, dtype=float) - H_POSE @ self.x
        for idx in (3, 4, 5):
            innov[idx] = float(wrap_pi(innov[idx]))
        S = H_POSE @ self.P @ H_POSE.T + R_mat
        S_inv = np.linalg.inv(S)
        nis = float(innov @ S_inv @ innov)
        if self.noise.nis_gate is not None and nis > self.noise.nis_gate:
            return nis, False, innov

        K = self.P @ H_POSE.T @ S_inv
        self.x = self.x + K @ innov
        for idx in ANGLE_IDX:
            self.x[idx] = float(wrap_pi(self.x[idx]))
        max_st = 1.5 * self.rover.params.max_steer_rad
        self.x[ISTEER] = float(np.clip(self.x[ISTEER], -max_st, max_st))
        min_v_lag = -1.0 if self.rover.params.reverse else 0.0
        self.x[IV_LAG] = float(np.clip(self.x[IV_LAG], min_v_lag, 1.0))
        I_KH = np.eye(NX) - K @ H_POSE
        self.P = I_KH @ self.P @ I_KH.T + K @ R_mat @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return nis, True, innov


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
