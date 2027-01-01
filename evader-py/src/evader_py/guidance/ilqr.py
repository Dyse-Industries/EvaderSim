"""Control-limited (2D Box-DDP) iLQR solver for ``Rover`` trajectories."""

from __future__ import annotations

import math
from collections.abc import Callable

import numpy as np

from evader_py.guidance.plan import IlqrConfig, TrajectoryPlan
from evader_py.vehicles.rover import (
    IPITCH,
    IROLL,
    IV,
    IX,
    IY,
    IYAW,
    NU,
    NX,
    Rover,
    RoverParams,
    wrap_pi,
)
from evader_py.vehicles.rover_dynamics import _batch_linearize, _rk4_step

# Stage cost callable: (k, x, u) -> (cost, lx, lu, lxx, luu, lux)
StageCostFn = Callable[
    [int, np.ndarray, np.ndarray],
    tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray],
]

# Terminal cost callable: (x) -> (cost, lx, lxx)
TerminalCostFn = Callable[[np.ndarray], tuple[float, np.ndarray, np.ndarray]]


def _planar_world_velocity(x: np.ndarray) -> tuple[float, float]:
    """World-frame planar CG velocity ``(vx_w, vy_w)`` for ``x``."""
    v = float(x[IV])
    cp = math.cos(float(x[IPITCH]))
    yaw = float(x[IYAW])
    return v * cp * math.cos(yaw), v * cp * math.sin(yaw)


def _velocity_cost_derivatives(
    x: np.ndarray,
    ref_vx_w: float,
    ref_vy_w: float,
    q_v: float,
    lx: np.ndarray,
    lxx: np.ndarray,
) -> float:
    """Accumulate Gauss-Newton gradient and PSD Hessian of ``0.5 * q_v * ||v^W(x) - v^W_ref||^2``."""
    if q_v <= 0.0:
        return 0.0
    v = float(x[IV])
    pitch = float(x[IPITCH])
    yaw = float(x[IYAW])
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    evx = v * cp * cy - ref_vx_w
    evy = v * cp * sy - ref_vy_w

    # Jacobian rows jx = d(vx_w)/dx, jy = d(vy_w)/dx on active columns (IPITCH, IYAW, IV)
    jx_p, jy_p = -v * sp * cy, -v * sp * sy
    jx_y, jy_y = -v * cp * sy, v * cp * cy
    jx_v, jy_v = cp * cy, cp * sy

    lx[IPITCH] += q_v * (jx_p * evx + jy_p * evy)
    lx[IYAW] += q_v * (jx_y * evx + jy_y * evy)
    lx[IV] += q_v * (jx_v * evx + jy_v * evy)

    lxx[IPITCH, IPITCH] += q_v * (jx_p * jx_p + jy_p * jy_p)
    lxx[IPITCH, IYAW] += q_v * (jx_p * jx_y + jy_p * jy_y)
    lxx[IYAW, IPITCH] = lxx[IPITCH, IYAW]
    lxx[IPITCH, IV] += q_v * (jx_p * jx_v + jy_p * jy_v)
    lxx[IV, IPITCH] = lxx[IPITCH, IV]
    lxx[IYAW, IYAW] += q_v * (jx_y * jx_y + jy_y * jy_y)
    lxx[IYAW, IV] += q_v * (jx_y * jx_v + jy_y * jy_v)
    lxx[IV, IYAW] = lxx[IYAW, IV]
    lxx[IV, IV] += q_v * (jx_v * jx_v + jy_v * jy_v)

    return 0.5 * q_v * (evx * evx + evy * evy)


def _stage_cost_breakdown(
    x: np.ndarray,
    ref_x: np.ndarray,
    du: np.ndarray,
    cfg: IlqrConfig,
) -> tuple[float, float, float, float]:
    """Decompose tracking stage cost into position, yaw, world-velocity, and control terms."""
    dx = float(x[IX] - ref_x[IX])
    dy = float(x[IY] - ref_x[IY])
    dyaw = float(wrap_pi(float(x[IYAW]) - float(ref_x[IYAW])))
    vx_w, vy_w = _planar_world_velocity(x)
    rvx_w, rvy_w = _planar_world_velocity(ref_x)
    evx, evy = vx_w - rvx_w, vy_w - rvy_w

    c_pos = 0.5 * cfg.track_q_pos * (dx * dx + dy * dy)
    c_yaw = 0.5 * cfg.track_q_yaw * (dyaw * dyaw)
    c_v = 0.5 * cfg.track_q_v * (evx * evx + evy * evy)
    c_u = 0.5 * (
        cfg.track_r_steer * float(du[0] * du[0]) + cfg.track_r_throttle * float(du[1] * du[1])
    )
    return c_pos, c_yaw, c_v, c_u


def _tracking_costs(
    ref_states: np.ndarray,
    ref_controls: np.ndarray,
    config: IlqrConfig | None = None,
) -> tuple[StageCostFn, TerminalCostFn]:
    """Quadratic position + world-velocity tracking costs over a reference trajectory slice."""
    cfg = config or IlqrConfig()
    r_diag = np.array([cfg.track_r_steer, cfg.track_r_throttle], dtype=float)
    luu_const = np.diag(r_diag)
    lux_const = np.zeros((NU, NX), dtype=float)
    q_pos, q_yaw, q_v = cfg.track_q_pos, cfg.track_q_yaw, cfg.track_q_v
    qt_pos, qt_yaw, qt_v = cfg.track_q_term_pos, cfg.track_q_term_yaw, cfg.track_q_term_v

    ref_cp = np.cos(ref_states[:, IPITCH])
    ref_vx_w = ref_states[:, IV] * ref_cp * np.cos(ref_states[:, IYAW])
    ref_vy_w = ref_states[:, IV] * ref_cp * np.sin(ref_states[:, IYAW])

    def stage(
        k: int, x: np.ndarray, u: np.ndarray
    ) -> tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        ref = ref_states[k]
        u_ref = ref_controls[k]
        dx = float(x[IX] - ref[IX])
        dy = float(x[IY] - ref[IY])
        du = u - u_ref

        lx = np.zeros(NX, dtype=float)
        lxx = np.zeros((NX, NX), dtype=float)
        lx[IX], lx[IY] = q_pos * dx, q_pos * dy
        lxx[IX, IX] = lxx[IY, IY] = q_pos
        cost = 0.5 * q_pos * (dx * dx + dy * dy) + 0.5 * float(r_diag @ (du * du))

        if q_yaw > 0.0:
            dyaw = float(wrap_pi(float(x[IYAW]) - float(ref[IYAW])))
            cost += 0.5 * q_yaw * dyaw * dyaw
            lx[IYAW] += q_yaw * dyaw
            lxx[IYAW, IYAW] += q_yaw

        cost += _velocity_cost_derivatives(x, float(ref_vx_w[k]), float(ref_vy_w[k]), q_v, lx, lxx)
        return cost, lx, r_diag * du, lxx, luu_const, lux_const

    def terminal(x: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
        ref = ref_states[-1]
        dx = float(x[IX] - ref[IX])
        dy = float(x[IY] - ref[IY])
        lx = np.zeros(NX, dtype=float)
        lxx = np.zeros((NX, NX), dtype=float)
        lx[IX], lx[IY] = qt_pos * dx, qt_pos * dy
        lxx[IX, IX] = lxx[IY, IY] = qt_pos
        cost = 0.5 * qt_pos * (dx * dx + dy * dy)

        if qt_yaw > 0.0:
            dyaw = float(wrap_pi(float(x[IYAW]) - float(ref[IYAW])))
            cost += 0.5 * qt_yaw * dyaw * dyaw
            lx[IYAW] += qt_yaw * dyaw
            lxx[IYAW, IYAW] += qt_yaw

        cost += _velocity_cost_derivatives(
            x, float(ref_vx_w[-1]), float(ref_vy_w[-1]), qt_v, lx, lxx
        )
        return cost, lx, lxx

    return stage, terminal


def _rollout(
    rover: Rover, x0: np.ndarray, u_seq: np.ndarray, dt: float
) -> tuple[np.ndarray, np.ndarray]:
    n = len(u_seq)
    xs = np.zeros((n + 1, NX), dtype=float)
    us = np.zeros((n, NU), dtype=float)
    xs[0] = x0
    for k in range(n):
        us[k] = rover.clip_input(u_seq[k])
        xs[k + 1] = _rk4_step(rover, xs[k], us[k], dt)
    return xs, us


def _total_cost(
    xs: np.ndarray, us: np.ndarray, stage: StageCostFn, terminal: TerminalCostFn
) -> float:
    return float(sum(stage(k, xs[k], us[k])[0] for k in range(len(us))) + terminal(xs[-1])[0])


def _solve_box_qp_2d(
    h_mat: np.ndarray,
    g_vec: np.ndarray,
    qux: np.ndarray,
    lo: np.ndarray,
    hi: np.ndarray,
) -> tuple[np.ndarray, np.ndarray] | None:
    """Exact active-set KKT solver for 2-variable Box-QP ``min_{lo <= k <= hi} 0.5 k^T H k + g^T k``."""
    h00, h01, h11 = float(h_mat[0, 0]), float(h_mat[0, 1]), float(h_mat[1, 1])
    det = h00 * h11 - h01 * h01
    if h00 <= 0.0 or h11 <= 0.0 or det <= 1e-18:
        return None

    g0, g1 = float(g_vec[0]), float(g_vec[1])
    l0, l1 = float(lo[0]), float(lo[1])
    u0, u1 = float(hi[0]), float(hi[1])

    # 1. Unconstrained interior check
    inv_det = 1.0 / det
    k0 = (-h11 * g0 + h01 * g1) * inv_det
    k1 = (h01 * g0 - h00 * g1) * inv_det
    if l0 <= k0 <= u0 and l1 <= k1 <= u1:
        k_ff = np.array([k0, k1], dtype=float)
        k_fb = np.empty((NU, NX), dtype=float)
        k_fb[0] = (-h11 * qux[0] + h01 * qux[1]) * inv_det
        k_fb[1] = (h01 * qux[0] - h00 * qux[1]) * inv_det
        return k_ff, k_fb

    tol = 1e-10
    # 2. Channel 0 clamped at bound b0, channel 1 free
    for is_lo, b0 in ((True, l0), (False, u0)):
        c1 = -(g1 + h01 * b0) / h11
        if l1 - tol <= c1 <= u1 + tol:
            c1_c = min(u1, max(l1, c1))
            grad0 = h00 * b0 + h01 * c1_c + g0
            if (l0 == u0) or (is_lo and grad0 >= -tol) or (not is_lo and grad0 <= tol):
                k_fb = np.zeros((NU, NX), dtype=float)
                k_fb[1] = -qux[1] / h11
                return np.array([b0, c1_c], dtype=float), k_fb

    # 3. Channel 1 clamped at bound b1, channel 0 free
    for is_lo, b1 in ((True, l1), (False, u1)):
        c0 = -(g0 + h01 * b1) / h00
        if l0 - tol <= c0 <= u0 + tol:
            c0_c = min(u0, max(l0, c0))
            grad1 = h01 * c0_c + h11 * b1 + g1
            if (l1 == u1) or (is_lo and grad1 >= -tol) or (not is_lo and grad1 <= tol):
                k_fb = np.zeros((NU, NX), dtype=float)
                k_fb[0] = -qux[0] / h00
                return np.array([c0_c, b1], dtype=float), k_fb

    # 4. Both channels clamped at one of the 4 box vertices
    best_val = math.inf
    best_k = (0.0, 0.0)
    for b0 in (l0, u0):
        for b1 in (l1, u1):
            val = 0.5 * (h00 * b0 * b0 + 2.0 * h01 * b0 * b1 + h11 * b1 * b1) + g0 * b0 + g1 * b1
            if val < best_val:
                best_val = val
                best_k = (b0, b1)
    return np.array(best_k, dtype=float), np.zeros((NU, NX), dtype=float)


def _backward_pass(
    rover: Rover,
    xs: np.ndarray,
    us: np.ndarray,
    dt: float,
    reg: float,
    stage: StageCostFn,
    terminal: TerminalCostFn,
) -> tuple[np.ndarray, np.ndarray, float, float] | None:
    """Control-limited (Box-DDP) Riccati backward pass over ``(xs, us)``."""
    n = len(us)
    k_ff = np.zeros((n, NU), dtype=float)
    k_fb = np.zeros((n, NU, NX), dtype=float)
    u_min = np.array([-1.0, -1.0 if rover.params.reverse else 0.0], dtype=float)
    u_max = np.array([1.0, 1.0], dtype=float)

    f_all, g_all = _batch_linearize(rover, xs, us, dt)
    _, vx, vxx = terminal(xs[-1])
    dv_lin = dv_quad = 0.0
    for k in range(n - 1, -1, -1):
        fx, fu = f_all[k], g_all[k]
        _, lx, lu, lxx, luu, lux = stage(k, xs[k], us[k])
        qx = lx + fx.T @ vx
        qu = lu + fu.T @ vx
        qxx = lxx + fx.T @ vxx @ fx
        quu = luu + fu.T @ vxx @ fu
        qux = lux + fu.T @ vxx @ fx

        h_mat = 0.5 * (quu + quu.T) + reg * np.eye(NU)
        lo = np.minimum(0.0, u_min - us[k])
        hi = np.maximum(0.0, u_max - us[k])
        qp = _solve_box_qp_2d(h_mat, qu, qux, lo, hi)
        if qp is None:
            return None
        kk, kk_fb = qp
        k_ff[k], k_fb[k] = kk, kk_fb
        dv_lin += float(qu @ kk)
        dv_quad += 0.5 * float(kk @ quu @ kk)
        vx = qx + kk_fb.T @ quu @ kk + kk_fb.T @ qu + qux.T @ kk
        vxx = qxx + kk_fb.T @ quu @ kk_fb + kk_fb.T @ qux + qux.T @ kk_fb
        vxx = 0.5 * (vxx + vxx.T)
    return k_ff, k_fb, dv_lin, dv_quad


ARMIJO_C1 = 1e-4  # minimum accepted fraction of the predicted decrease


def _line_search(
    rover: Rover,
    xs: np.ndarray,
    us: np.ndarray,
    bp: tuple[np.ndarray, np.ndarray, float, float],
    dt: float,
    cost: float,
    stage: StageCostFn,
    terminal: TerminalCostFn,
) -> tuple[np.ndarray, np.ndarray, float] | None:
    k_ff, k_fb, dv_lin, dv_quad = bp
    for alpha in (1.0, 0.5, 0.25, 0.1, 0.05):
        c_xs = np.zeros_like(xs)
        c_us = np.zeros_like(us)
        c_xs[0] = xs[0]
        for k in range(len(us)):
            dx = c_xs[k] - xs[k]
            dx[IROLL] = float(wrap_pi(dx[IROLL]))
            dx[IPITCH] = float(wrap_pi(dx[IPITCH]))
            dx[IYAW] = float(wrap_pi(dx[IYAW]))
            c_us[k] = rover.clip_input(us[k] + alpha * k_ff[k] + k_fb[k] @ dx)
            c_xs[k + 1] = _rk4_step(rover, c_xs[k], c_us[k], dt)
        c_cost = _total_cost(c_xs, c_us, stage, terminal)
        predicted = -(alpha * dv_lin + alpha * alpha * dv_quad)
        decrease = cost - c_cost
        if math.isfinite(c_cost) and decrease > 0.0 and decrease >= ARMIJO_C1 * predicted:
            return c_xs, c_us, c_cost
    return None


class RoverPlanner:
    """Reusable control-limited iLQR planner over ``Rover`` dynamics."""

    def __init__(
        self,
        params: RoverParams | None = None,
        *,
        dt: float | None = None,
        max_iterations: int | None = None,
        config: IlqrConfig | None = None,
    ) -> None:
        """Initialize the planner with rover parameters and solver configuration."""
        cfg = config or IlqrConfig()
        self._config = cfg
        self._rover = Rover(params or RoverParams())
        self.dt = float(cfg.dt if dt is None else dt)
        self.max_iterations = int(
            cfg.local_max_iterations if max_iterations is None else max_iterations
        )

    @property
    def params(self) -> RoverParams:
        """Active rover model parameters."""
        return self._rover.params

    def update_params(self, params: RoverParams) -> None:
        """Swap rover model parameters."""
        self._rover = Rover(params)

    def update_config(self, config: IlqrConfig) -> None:
        """Apply updated solver/cost configuration."""
        self._config = config
        self.dt = float(config.dt)
        self.max_iterations = int(config.local_max_iterations)

    def solve(
        self,
        x0: np.ndarray,
        u_init: np.ndarray,
        stage: StageCostFn,
        terminal: TerminalCostFn,
        *,
        dt: float | None = None,
    ) -> TrajectoryPlan:
        """Optimize a trajectory from ``x0`` for any stage/terminal cost pair."""
        step_dt = self.dt if dt is None else float(dt)
        x0_arr = np.asarray(x0, dtype=float)
        if x0_arr.shape != (NX,) or step_dt <= 0.0 or len(u_init) < 1:
            raise ValueError("invalid x0, dt, or u_init")

        xs, us = _rollout(self._rover, x0_arr, np.asarray(u_init, dtype=float), step_dt)
        cost = _total_cost(xs, us, stage, terminal)
        reg = 1e-3
        last_valid_reg = reg
        iters = 0

        for it in range(1, self.max_iterations + 1):
            iters = it
            bp = _backward_pass(self._rover, xs, us, step_dt, reg, stage, terminal)
            if bp is not None and float(np.max(np.abs(bp[0]))) < 1e-5:
                return TrajectoryPlan(step_dt, xs, us, bp[1], self._rover.params, cost, iters)
            ls = (
                None
                if bp is None
                else _line_search(self._rover, xs, us, bp, step_dt, cost, stage, terminal)
            )
            if ls is None:
                reg = min(reg * 5.0, 1e6)
                if reg >= 1e6:
                    break
                continue
            new_xs, new_us, new_cost = ls
            improvement = cost - new_cost
            xs, us, cost = new_xs, new_us, new_cost
            last_valid_reg = reg
            reg = max(reg / 5.0, 1e-6)
            if improvement < 1e-4:
                break

        # Linearize exported TVLQR feedback gains around the final accepted trajectory (xs, us).
        final_bp = _backward_pass(self._rover, xs, us, step_dt, 1e-6, stage, terminal)
        if final_bp is None:
            final_bp = _backward_pass(self._rover, xs, us, step_dt, last_valid_reg, stage, terminal)
        gains = final_bp[1] if final_bp is not None else np.zeros((len(us), NU, NX), dtype=float)
        return TrajectoryPlan(step_dt, xs, us, gains, self._rover.params, cost, iters)
