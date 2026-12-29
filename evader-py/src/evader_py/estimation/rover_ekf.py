"""Terrain-aware rover extended Kalman filters over ``RoverROM`` and 35-state ``RigidBodyNLRover``."""

from __future__ import annotations

import math
from dataclasses import dataclass, fields
from typing import Any

import numpy as np
from scipy.linalg import expm
from scipy.stats import chi2

from evader_py.json_params import JsonParams
from evader_py.terrain import TerrainSurface
from evader_py.vehicles.rover import (
    EDP,
    EDTHETA,
    IP,
    IPITCH,
    IQ,
    IROLL,
    ISTEER,
    IV_LAG,
    IX,
    IY,
    IYAW,
    NDX_NL,
    NX,
    NX_NL,
    RigidBodyNLRover,
    RoverParams,
    RoverROM,
    boxminus_nl,
    boxplus_nl,
    quat_conj,
    quat_from_rpy,
    quat_log,
    quat_multiply,
    quat_to_rotmat,
    skew3,
    wrap_pi,
)
from evader_py.vehicles.rover_dynamics import _rk4_step

ANGLE_IDX = (IROLL, IPITCH, IYAW)
H_POSE = np.hstack([np.eye(6, dtype=float), np.zeros((6, NX - 6), dtype=float)])
_EYE_NX = np.eye(NX, dtype=float)
_EYE_NDX_NL = np.eye(NDX_NL, dtype=float)


@dataclass(frozen=True)
class EkfNoiseParams(JsonParams):
    """Process, terrain, and 6DoF PnP measurement noise standard deviations."""

    # Continuous-time process noise std per sqrt(s) on RoverROM: [px, py, pz, roll, pitch, yaw, v, steer, u_v_lag]
    q_std_per_sqrt_s: tuple[float, ...] = (0.05, 0.05, 0.03, 0.03, 0.03, 0.08, 0.35, 0.08, 0.15)
    # 6DoF PnP pose measurement std: [px, py, pz, roll, pitch, yaw]
    r_pose_std: tuple[float, ...] = (0.12, 0.12, 0.20, 0.08, 0.08, 0.09)
    # Initial state std: [px, py, pz, roll, pitch, yaw, v, steer, u_v_lag]
    p0_std: tuple[float, ...] = (0.25, 0.25, 0.25, 0.10, 0.10, 0.20, 0.50, 0.10, 0.20)
    # 6-DoF chi2 outlier gate (None disables gating; chi2.ppf(0.99, 6) = 16.81)
    nis_gate: float | None = float(chi2.ppf(0.99, 6))
    # Optional terrain-surface pseudo-measurement std [z_m, roll_rad, pitch_rad] when confidence > 0
    r_terrain_std: tuple[float, float, float] = (0.10, 0.06, 0.06)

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
            elif k in ("r_pose_std", "r_terrain_std"):
                kwargs[k] = tuple(float(x) for x in v)
            elif k == "nis_gate":
                kwargs[k] = None if v is None or float(v) <= 0.0 else float(v)
            else:
                kwargs[k] = v
        return cls(**kwargs)

    @property
    def Q_rate(self) -> np.ndarray:
        """Continuous-time process noise rate matrix (9x9)."""
        return np.diag(np.asarray(self.q_std_per_sqrt_s, dtype=float) ** 2)

    @property
    def R_pose(self) -> np.ndarray:
        """6DoF pose measurement noise covariance (6x6)."""
        return np.diag(np.asarray(self.r_pose_std, dtype=float) ** 2)

    @property
    def P0(self) -> np.ndarray:
        """Initial state covariance (9x9)."""
        return np.diag(np.asarray(self.p0_std, dtype=float) ** 2)


class RoverEkf:
    """Reduced-state EKF over ``RoverROM`` derived from ``RigidBodyNLRover`` with ``TerrainSurface`` coupling.

    Accepts either a ``RigidBodyNLRover`` (deriving its ``RoverROM`` automatically) or a ``RoverROM``,
    plus an optional ``TerrainSurface`` that settles/couples elevation and slope during prediction
    and resets.
    """

    def __init__(
        self,
        rover: RigidBodyNLRover | RoverROM | RoverParams | None = None,
        noise: EkfNoiseParams | None = None,
        *,
        surface: TerrainSurface | None = None,
        use_rk4: bool = False,
        couple_terrain: bool = False,
    ) -> None:
        """Initialize the filter. ``use_rk4=True`` avoids ``solve_ivp`` overhead in real-time loops."""
        self.surface: TerrainSurface | None = surface
        self.couple_terrain = bool(couple_terrain)
        self._nl_rover: RigidBodyNLRover
        self._rom: RoverROM
        self._bind_rover(rover)

        self._noise = noise or EkfNoiseParams()
        self._Q_rate = self._noise.Q_rate
        self._R_pose = self._noise.R_pose
        self._P0 = self._noise.P0
        self.use_rk4 = bool(use_rk4)
        self.x: np.ndarray | None = None
        self.P: np.ndarray | None = None

    def _bind_rover(self, rover: RigidBodyNLRover | RoverROM | RoverParams | None) -> None:
        if isinstance(rover, RigidBodyNLRover):
            self._nl_rover = rover
            if self.surface is None:
                self.surface = rover.surface
            self._rom = rover.derive_rom(surface=self.surface if self.couple_terrain else None)
        elif isinstance(rover, RoverROM):
            if self.surface is None and rover.surface is not None:
                self.surface = rover.surface
            self._nl_rover = RigidBodyNLRover(rover.params, surface=self.surface)
            self._rom = RoverROM(
                rover.params, surface=self.surface if self.couple_terrain else rover.surface
            )
        elif isinstance(rover, RoverParams):
            self._nl_rover = RigidBodyNLRover(rover, surface=self.surface)
            self._rom = self._nl_rover.derive_rom(
                surface=self.surface if self.couple_terrain else None
            )
        else:
            self._nl_rover = RigidBodyNLRover(surface=self.surface)
            self._rom = self._nl_rover.derive_rom(
                surface=self.surface if self.couple_terrain else None
            )

    @property
    def rover(self) -> RoverROM:
        """Active derived ``RoverROM`` propagation model."""
        return self._rom

    @rover.setter
    def rover(self, value: RigidBodyNLRover | RoverROM | RoverParams) -> None:
        self._bind_rover(value)

    @property
    def nl_rover(self) -> RigidBodyNLRover:
        """Underlying 35-state ``RigidBodyNLRover`` instance."""
        return self._nl_rover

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

    def _max_steer_bound(self) -> float:
        st = self._rom.params.steering
        g_max = max(
            1.0,
            abs(st.gain_fwd_left),
            abs(st.gain_fwd_right),
            abs(st.gain_rev_left),
            abs(st.gain_rev_right),
        )
        return max(1.5 * st.max_steer_rad * g_max, abs(st.delta_max_rad), abs(st.delta_min_rad))

    def reset(
        self,
        x0: np.ndarray,
        P0: np.ndarray | None = None,
        *,
        settle_terrain: bool = False,
    ) -> None:
        """Initialize or reseed state mean and covariance."""
        arr = np.asarray(x0, dtype=float)
        if arr.shape == (NX_NL,):
            arr = self._nl_rover.project_to_rom(arr)
        self.x = arr.copy()
        if settle_terrain and self.surface is not None:
            self.x = self._rom.settle_on_surface(self.x, self.surface)
        for idx in ANGLE_IDX:
            self.x[idx] = math.remainder(float(self.x[idx]), math.tau)
        max_st = self._max_steer_bound()
        self.x[ISTEER] = max(-max_st, min(max_st, float(self.x[ISTEER])))
        min_v_lag = -1.0 if self._rom.params.reverse else 0.0
        self.x[IV_LAG] = max(min_v_lag, min(1.0, float(self.x[IV_LAG])))
        self.P = (self._P0 if P0 is None else np.asarray(P0, dtype=float)).copy()

    def predict(
        self,
        u: np.ndarray,
        dt: float,
        max_substep_s: float = 0.05,
        *,
        surface: TerrainSurface | None = None,
    ) -> None:
        """Propagate state and covariance forward by ``dt`` under held command ``u``."""
        if self.x is None or self.P is None:
            raise RuntimeError("RoverEkf.predict called before reset")
        self.x, self.P = self.propagate(self.x, self.P, u, dt, max_substep_s, surface=surface)
        surf = self.surface if surface is None else surface
        if self.couple_terrain and surf is not None:
            self.update_terrain(surf)

    def propagate(
        self,
        x: np.ndarray,
        P: np.ndarray,
        u: np.ndarray,
        dt: float,
        max_substep_s: float = 0.05,
        *,
        surface: TerrainSurface | None = None,
    ) -> tuple[np.ndarray, np.ndarray]:
        """``(x, P)`` propagated by ``dt`` under held command ``u``. The filter is unchanged."""
        if dt <= 0.0:
            return x, P
        surf = (self.surface if surface is None else surface) if self.couple_terrain else None
        n_sub = max(1, math.ceil(float(dt) / max_substep_s))
        h = float(dt) / n_sub
        Q_h = self._Q_rate * h
        for _ in range(n_sub):
            F = expm(self._rom.continuous_jacobians(x, u)[0] * h)
            if self.use_rk4:
                x = _rk4_step(self._rom, x, u, h)
                if surf is not None:
                    x = self._rom.settle_on_surface(x, surf)
            else:
                x = self._rom.step(x, u, h, surface=surf)
            P = F @ P @ F.T + Q_h
        return x, 0.5 * (P + P.T)

    def update_terrain(self, surface: TerrainSurface | None = None) -> bool:
        """Apply confidence-weighted terrain elevation/slope pseudo-measurement on ``[pz, roll, pitch]``."""
        if self.x is None or self.P is None:
            return False
        surf = self.surface if surface is None else surface
        if surf is None:
            return False
        sq = surf.query(np.array([float(self.x[IX]), float(self.x[IY])], dtype=float))
        conf = float(sq.confidence)
        if conf <= 1e-3:
            return False

        gx, gy = float(sq.grad[0]), float(sq.grad[1])
        cy, sy = math.cos(float(self.x[IYAW])), math.sin(float(self.x[IYAW]))
        z_terr = np.array(
            [
                float(sq.z_effective) + self._rom.params.beacon_height_m,
                math.atan(-gx * sy + gy * cy),
                math.atan(gx * cy + gy * sy),
            ],
            dtype=float,
        )
        idx = [2, IROLL, IPITCH]
        innov = z_terr - self.x[idx]
        innov[1] = math.remainder(float(innov[1]), math.tau)
        innov[2] = math.remainder(float(innov[2]), math.tau)

        R_terr = np.diag((np.asarray(self._noise.r_terrain_std, dtype=float) ** 2) / conf)
        P_sub = self.P[np.ix_(idx, idx)]
        S_inv = np.linalg.inv(P_sub + R_terr)
        K = self.P[:, idx] @ S_inv
        self.x = self.x + K @ innov
        for a_idx in ANGLE_IDX:
            self.x[a_idx] = math.remainder(float(self.x[a_idx]), math.tau)
        I_KH = _EYE_NX.copy()
        I_KH[:, idx] -= K
        self.P = I_KH @ self.P @ I_KH.T + K @ R_terr @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return True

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
        innov[3] = math.remainder(float(innov[3]), math.tau)
        innov[4] = math.remainder(float(innov[4]), math.tau)
        innov[5] = math.remainder(float(innov[5]), math.tau)
        S = self.P[:6, :6] + R_mat
        S_inv = np.linalg.inv(S)
        nis = float(innov @ S_inv @ innov)
        if self._noise.nis_gate is not None and not nis <= self._noise.nis_gate:
            return nis, False, innov

        K = self.P[:, :6] @ S_inv
        self.x = self.x + K @ innov
        for idx in ANGLE_IDX:
            self.x[idx] = math.remainder(float(self.x[idx]), math.tau)
        max_st = self._max_steer_bound()
        self.x[ISTEER] = max(-max_st, min(max_st, float(self.x[ISTEER])))
        min_v_lag = -1.0 if self._rom.params.reverse else 0.0
        self.x[IV_LAG] = max(min_v_lag, min(1.0, float(self.x[IV_LAG])))
        I_KH = _EYE_NX.copy()
        I_KH[:, :6] -= K
        self.P = I_KH @ self.P @ I_KH.T + K @ R_mat @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return nis, True, innov


class FullRigidBodyRoverEkf:
    """Full 35-state (34-DoF tangent error-state) EKF over ``RigidBodyNLRover`` on ``SO(3) x R^31``.

    Propagates all 35 physical states (6-DOF pose/twist, 4 wheel spins, 8 slip relaxations,
    8 suspension states, and 2 actuators) with exact beacon lever-arm measurement updates.
    """

    def __init__(
        self,
        rover: RigidBodyNLRover | None = None,
        *,
        q_tangent_std: np.ndarray | None = None,
        r_pose_std: tuple[float, ...] = (0.12, 0.12, 0.20, 0.08, 0.08, 0.09),
        p0_tangent_std: np.ndarray | None = None,
        nis_gate: float | None = float(chi2.ppf(0.99, 6)),
    ) -> None:
        """Initialize the full 35-state manifold EKF."""
        self.rover = rover or RigidBodyNLRover()
        if q_tangent_std is None:
            q_vec = np.full(NDX_NL, 0.05, dtype=float)
            q_vec[6:12] = 0.25  # body linear & angular velocity rates
            q_vec[12:16] = 1.5  # wheel spin rates
            q_vec[16:24] = 0.15  # slip relaxation
            q_vec[24:32] = 0.02  # suspension compression & rate
        else:
            q_vec = np.asarray(q_tangent_std, dtype=float)
        if p0_tangent_std is None:
            p0_vec = np.full(NDX_NL, 0.15, dtype=float)
            p0_vec[0:3] = 0.25
            p0_vec[6:9] = 0.50
            p0_vec[12:16] = 2.0
        else:
            p0_vec = np.asarray(p0_tangent_std, dtype=float)

        self.Q_rate = np.diag(q_vec**2)
        self.R_pose = np.diag(np.asarray(r_pose_std, dtype=float) ** 2)
        self.P0 = np.diag(p0_vec**2)
        self.nis_gate = nis_gate
        self.x: np.ndarray | None = None
        self.P: np.ndarray | None = None

    def reset(self, x0: np.ndarray, P0: np.ndarray | None = None) -> None:
        """Reset 35-state mean (lifting from 9-state ROM if needed) and 34x34 tangent covariance."""
        arr = np.asarray(x0, dtype=float)
        if arr.shape == (NX,):
            arr = self.rover.lift_from_rom(arr)
        self.x = arr.copy()
        self.P = (self.P0 if P0 is None else np.asarray(P0, dtype=float)).copy()

    def predict(self, u: np.ndarray, dt: float, *, surface: TerrainSurface | None = None) -> None:
        """Propagate 35-state mean and 34x34 error-state covariance over ``dt``."""
        if self.x is None or self.P is None:
            raise RuntimeError("FullRigidBodyRoverEkf.predict called before reset")
        if dt <= 0.0:
            return
        F, _ = self.rover.linearize_tangent(self.x, u, dt, surface=surface)
        self.x = self.rover.step(self.x, u, dt, surface=surface)
        self.P = F @ self.P @ F.T + self.Q_rate * float(dt)
        self.P = 0.5 * (self.P + self.P.T)

    def update_pose(
        self, z_pose6: np.ndarray, R: np.ndarray | None = None
    ) -> tuple[float, bool, np.ndarray]:
        """Apply 6-DoF ``base_link`` beacon pose fix via COG lever-arm & SO(3) tangent update."""
        if self.x is None or self.P is None:
            raise RuntimeError("FullRigidBodyRoverEkf.update_pose called before reset")
        R_mat = self.R_pose if R is None else np.asarray(R, dtype=float)
        ch = self.rover.params.chassis
        R_wb = quat_to_rotmat(self.x[IQ])
        p_b = np.asarray(ch.p_beacon_b, dtype=float)
        pos_pred = self.x[IP] + R_wb @ p_b
        q_bcn_b = quat_from_rpy(*ch.rpy_beacon_b)
        q_pred = quat_multiply(self.x[IQ], q_bcn_b)
        q_meas = quat_from_rpy(float(z_pose6[3]), float(z_pose6[4]), float(z_pose6[5]))

        # Tangent innovation: position in W, attitude in beacon body frame so(3)
        dp = np.asarray(z_pose6[:3], dtype=float) - pos_pred
        dtheta = quat_log(quat_multiply(quat_conj(q_pred), q_meas))
        innov = np.concatenate((dp, dtheta))

        # Measurement Jacobian H (6 x 34):
        # d(pos_pred)/d(dp) = I_3, d(pos_pred)/d(dtheta_B) = -R_wb @ [p_b]_x
        # d(q_pred_err)/d(dtheta_B) = R_{B, beacon}^T
        H = np.zeros((6, NDX_NL), dtype=float)
        H[0:3, EDP] = np.eye(3, dtype=float)
        H[0:3, EDTHETA] = -R_wb @ skew3(p_b)
        H[3:6, EDTHETA] = ch.beacon_rot_b.T

        S = H @ self.P @ H.T + R_mat
        S_inv = np.linalg.inv(S)
        nis = float(innov @ S_inv @ innov)
        if self.nis_gate is not None and not nis <= self.nis_gate:
            return nis, False, innov

        K = self.P @ H.T @ S_inv
        dx = K @ innov
        self.x = boxplus_nl(self.x, dx)
        I_KH = _EYE_NDX_NL - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R_mat @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return nis, True, innov


class CorrectionFade:
    """Fades each pose correction into the output with time constant ``fade_s``."""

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
                self.offset[idx] = math.remainder(float(self.offset[idx]), math.tau)

    def output(self, x: np.ndarray, P: np.ndarray, t_s: float) -> tuple[np.ndarray, np.ndarray]:
        """``(x, P)`` to publish at ``t_s``. The inputs are unchanged."""
        if self.fade_s <= 0.0:
            return x, P
        dt = 0.0 if self._t_s is None else max(0.0, t_s - self._t_s)
        self._t_s = t_s
        self.offset = self.offset * math.exp(-dt / self.fade_s)
        x_out, P_out = x.copy(), P.copy()
        x_out[:6] += self.offset
        for idx in ANGLE_IDX:
            x_out[idx] = math.remainder(float(x_out[idx]), math.tau)
        P_out[:6, :6] += np.outer(self.offset, self.offset)
        return x_out, P_out


def state_error(x_est: np.ndarray, x_true: np.ndarray) -> np.ndarray:
    """Wrapped state error ``x_est - x_true`` (supports both 9-state ROM and 35-state NL)."""
    est = np.asarray(x_est, dtype=float)
    tru = np.asarray(x_true, dtype=float)
    if est.shape == (NX_NL,) and tru.shape == (NX_NL,):
        return boxminus_nl(est, tru)
    err = est - tru
    for idx in ANGLE_IDX:
        err[idx] = float(wrap_pi(err[idx]))
    return err


def compute_nees(err: np.ndarray, P: np.ndarray, idx: tuple[int, ...] | slice) -> float:
    """Normalized estimation error squared on the selected state subset."""
    e = err[list(idx)] if isinstance(idx, tuple) else err[idx]
    P_sub = P[np.ix_(idx, idx)] if isinstance(idx, tuple) else P[idx, idx]
    return float(e @ np.linalg.inv(P_sub) @ e)
