"""iLQR solver for ``Rover`` trajectories."""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence

import numpy as np

from evader_py.guidance.plan import IlqrConfig, TrajectoryPlan, validate_waypoints
from evader_py.guidance.playback import KTurnController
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


def _stage_cost_breakdown(
    dx: np.ndarray, du: np.ndarray, cfg: IlqrConfig
) -> tuple[float, float, float, float]:
    """Decompose quadratic tracking stage cost into position, yaw, speed, and control terms."""
    c_pos = 0.5 * cfg.track_q_pos * float(dx[IX] * dx[IX] + dx[IY] * dx[IY])
    c_yaw = 0.5 * cfg.track_q_yaw * float(dx[IYAW] * dx[IYAW])
    c_v = 0.5 * cfg.track_q_v * float(dx[IV] * dx[IV])
    c_u = 0.5 * (
        cfg.track_r_steer * float(du[0] * du[0]) + cfg.track_r_throttle * float(du[1] * du[1])
    )
    return c_pos, c_yaw, c_v, c_u


def _tracking_costs(
    ref_states: np.ndarray,
    ref_controls: np.ndarray,
    config: IlqrConfig | None = None,
) -> tuple[StageCostFn, TerminalCostFn]:
    """Quadratic stage and terminal costs tracking a slice of a nominal ``TrajectoryPlan``."""
    cfg = config or IlqrConfig()
    r_diag = np.array([cfg.track_r_steer, cfg.track_r_throttle], dtype=float)
    luu_const = np.diag(r_diag)
    lux_const = np.zeros((NU, NX), dtype=float)
    q_pos, q_yaw, q_v = cfg.track_q_pos, cfg.track_q_yaw, cfg.track_q_v
    qt_pos, qt_yaw, qt_v = cfg.track_q_term_pos, cfg.track_q_term_yaw, cfg.track_q_term_v

    def stage(
        k: int, x: np.ndarray, u: np.ndarray
    ) -> tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        ref = ref_states[k]
        u_ref = ref_controls[k]
        dx = float(x[IX] - ref[IX])
        dy = float(x[IY] - ref[IY])
        dyaw = float(wrap_pi(x[IYAW] - ref[IYAW]))
        dv = float(x[IV] - ref[IV])
        du = u - u_ref

        lx = np.zeros(NX, dtype=float)
        lxx = np.zeros((NX, NX), dtype=float)
        lx[IX], lx[IY], lx[IYAW], lx[IV] = q_pos * dx, q_pos * dy, q_yaw * dyaw, q_v * dv
        lxx[IX, IX] = lxx[IY, IY] = q_pos
        lxx[IYAW, IYAW] = q_yaw
        lxx[IV, IV] = q_v
        cost = (
            0.5 * q_pos * (dx * dx + dy * dy)
            + 0.5 * q_yaw * dyaw * dyaw
            + 0.5 * q_v * dv * dv
            + 0.5 * float(r_diag @ (du * du))
        )
        return cost, lx, r_diag * du, lxx, luu_const, lux_const

    def terminal(x: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
        ref = ref_states[-1]
        dx = float(x[IX] - ref[IX])
        dy = float(x[IY] - ref[IY])
        dyaw = float(wrap_pi(x[IYAW] - ref[IYAW]))
        dv = float(x[IV] - ref[IV])
        lx = np.zeros(NX, dtype=float)
        lxx = np.zeros((NX, NX), dtype=float)
        lx[IX], lx[IY], lx[IYAW], lx[IV] = qt_pos * dx, qt_pos * dy, qt_yaw * dyaw, qt_v * dv
        lxx[IX, IX] = lxx[IY, IY] = qt_pos
        lxx[IYAW, IYAW] = qt_yaw
        lxx[IV, IV] = qt_v
        return (
            0.5 * qt_pos * (dx * dx + dy * dy) + 0.5 * qt_yaw * dyaw * dyaw + 0.5 * qt_v * dv * dv,
            lx,
            lxx,
        )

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


def _backward_pass(
    rover: Rover,
    xs: np.ndarray,
    us: np.ndarray,
    dt: float,
    reg: float,
    stage: StageCostFn,
    terminal: TerminalCostFn,
) -> tuple[np.ndarray, np.ndarray] | None:
    n = len(us)
    k_ff = np.zeros((n, NU), dtype=float)
    k_fb = np.zeros((n, NU, NX), dtype=float)
    f_all, g_all = _batch_linearize(rover, xs, us, dt)
    _, vx, vxx = terminal(xs[-1])
    for k in range(n - 1, -1, -1):
        fx, fu = f_all[k], g_all[k]
        _, lx, lu, lxx, luu, lux = stage(k, xs[k], us[k])
        qx = lx + fx.T @ vx
        qu = lu + fu.T @ vx
        qxx = lxx + fx.T @ vxx @ fx
        quu = luu + fu.T @ vxx @ fu
        qux = lux + fu.T @ vxx @ fx
        try:
            chol = np.linalg.cholesky(0.5 * (quu + quu.T) + reg * np.eye(NU))
        except np.linalg.LinAlgError:
            return None
        sol = np.linalg.solve(chol.T, np.linalg.solve(chol, np.column_stack((-qu, -qux))))
        kk, kk_fb = sol[:, 0], sol[:, 1:]
        k_ff[k], k_fb[k] = kk, kk_fb
        vx = qx + kk_fb.T @ quu @ kk + kk_fb.T @ qu + qux.T @ kk
        vxx = qxx + kk_fb.T @ quu @ kk_fb + kk_fb.T @ qux + qux.T @ kk_fb
        vxx = 0.5 * (vxx + vxx.T)
    return k_ff, k_fb


def _line_search(
    rover: Rover,
    xs: np.ndarray,
    us: np.ndarray,
    gains: tuple[np.ndarray, np.ndarray],
    dt: float,
    cost: float,
    stage: StageCostFn,
    terminal: TerminalCostFn,
) -> tuple[np.ndarray, np.ndarray, float] | None:
    k_ff, k_fb = gains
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
        if math.isfinite(c_cost) and c_cost < cost:
            return c_xs, c_us, c_cost
    return None


def _waypoint_costs(
    ref_xy: np.ndarray,
    ref_v: np.ndarray,
    wp_steps: dict[int, tuple[float, float]],
    config: IlqrConfig | None = None,
) -> tuple[StageCostFn, TerminalCostFn]:
    """Bring-up (uncalibrated) quadratic stage and terminal costs for waypoints."""
    cfg = config or IlqrConfig()
    r_diag = np.array([cfg.r_steer, cfg.r_throttle], dtype=float)
    luu_const = np.diag(r_diag)
    lux_const = np.zeros((NU, NX), dtype=float)
    q_pos, q_wp, q_v = cfg.q_pos, cfg.q_wp, cfg.q_v
    qt_pos, qt_v = cfg.q_term_pos, cfg.q_term_v

    def stage(
        k: int, x: np.ndarray, u: np.ndarray
    ) -> tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        lx = np.zeros(NX, dtype=float)
        lxx = np.zeros((NX, NX), dtype=float)
        dx, dy = float(x[IX] - ref_xy[k, 0]), float(x[IY] - ref_xy[k, 1])
        cost = 0.5 * q_pos * (dx * dx + dy * dy)
        lx[IX], lx[IY] = q_pos * dx, q_pos * dy
        lxx[IX, IX] = lxx[IY, IY] = q_pos
        if k in wp_steps:
            wx, wy = x[IX] - wp_steps[k][0], x[IY] - wp_steps[k][1]
            cost += 0.5 * q_wp * float(wx * wx + wy * wy)
            lx[IX] += q_wp * float(wx)
            lx[IY] += q_wp * float(wy)
            lxx[IX, IX] += q_wp
            lxx[IY, IY] += q_wp
        v = float(x[IV])
        dv = abs(v) - float(ref_v[k])
        cost += 0.5 * q_v * dv * dv + 0.5 * float(r_diag @ (u * u))
        lx[IV] = q_v * dv * (1.0 if v >= 0.0 else -1.0)
        lxx[IV, IV] = q_v
        return cost, lx, r_diag * u, lxx, luu_const, lux_const

    def terminal(x: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
        dx, dy, v = float(x[IX] - ref_xy[-1, 0]), float(x[IY] - ref_xy[-1, 1]), float(x[IV])
        lx = np.zeros(NX, dtype=float)
        lxx = np.zeros((NX, NX), dtype=float)
        lx[IX], lx[IY] = qt_pos * dx, qt_pos * dy
        lxx[IX, IX] = lxx[IY, IY] = qt_pos
        lxx[IV, IV] = qt_v
        lx[IV] = qt_v * v
        v_cost = 0.5 * qt_v * v * v
        return 0.5 * qt_pos * (dx * dx + dy * dy) + v_cost, lx, lxx

    return stage, terminal


def _waypoint_reference(
    x0: np.ndarray,
    xs: Sequence[float],
    ys: Sequence[float],
    vs: Sequence[float],
    dt: float,
    top_speed_mps: float,
) -> tuple[np.ndarray, np.ndarray, dict[int, tuple[float, float]]]:
    wps = validate_waypoints(xs, ys, vs)
    ref_xy = [(float(x0[IX]), float(x0[IY]))]
    ref_v = [min(wps[0][2], top_speed_mps)]
    wp_steps: dict[int, tuple[float, float]] = {}
    px, py = ref_xy[0]
    for xi, yi, vi in wps:
        spd = min(vi, top_speed_mps)
        steps = max(2, math.ceil((1.35 * math.hypot(xi - px, yi - py) / max(spd, 0.1)) / dt))
        for j in range(1, steps + 1):
            frac = j / steps
            ref_xy.append((px + frac * (xi - px), py + frac * (yi - py)))
            ref_v.append(spd)
        wp_steps[len(ref_xy) - 1] = (xi, yi)
        px, py = xi, yi

    return np.asarray(ref_xy, dtype=float), np.asarray(ref_v, dtype=float), wp_steps


class RoverPlanner:
    """Reusable iLQR planner over ``Rover`` dynamics, shared across goal actions."""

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
        self.max_iterations = int(cfg.max_iterations if max_iterations is None else max_iterations)

    @property
    def params(self) -> RoverParams:
        """Active rover model parameters."""
        return self._rover.params

    def update_params(self, params: RoverParams) -> None:
        """Swap rover model parameters (e.g. from ``/ugv/description/models``)."""
        self._rover = Rover(params)

    def update_config(self, config: IlqrConfig) -> None:
        """Apply updated solver/cost configuration."""
        self._config = config
        self.dt = float(config.dt)
        self.max_iterations = int(config.max_iterations)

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
        gains = np.zeros((len(us), NU, NX), dtype=float)
        reg = 1e-3
        iters = 0

        for it in range(1, self.max_iterations + 1):
            iters = it
            bp = _backward_pass(self._rover, xs, us, step_dt, reg, stage, terminal)
            if bp is not None and it == 1:
                gains = bp[1]
            if bp is not None and float(np.max(np.abs(bp[0]))) < 1e-5:
                gains = bp[1]
                break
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
            gains = bp[1]
            reg = max(reg / 5.0, 1e-6)
            if improvement < 1e-4:
                break

        return TrajectoryPlan(step_dt, xs, us, gains, self._rover.params, cost, iters)

    def plan_waypoints(
        self,
        x0: np.ndarray,
        x: Sequence[float],
        y: Sequence[float],
        v: Sequence[float],
        *,
        dt: float | None = None,
    ) -> TrajectoryPlan:
        """Plan a rover-feasible trajectory through ENU waypoints ``(x, y, v)``."""
        step_dt = self.dt if dt is None else float(dt)
        ref_xy, ref_v, wp_steps = _waypoint_reference(
            x0, x, y, v, step_dt, self._rover.params.top_speed_mps
        )
        ctrl = KTurnController(
            x,
            y,
            [float(vi) / 1.35 for vi in v],
            self._rover.params,
            reverse_threshold_rad=math.pi,
        )
        u_init = np.zeros((len(ref_xy) - 1, NU), dtype=float)
        s = np.asarray(x0, dtype=float).copy()
        for k in range(len(u_init)):
            cmd = ctrl.step(float(s[IX]), float(s[IY]), float(s[IYAW]))
            if cmd is not None:
                u_init[k] = self._rover.clip_input(np.array([cmd.steer, cmd.throttle], dtype=float))
            s = _rk4_step(self._rover, s, u_init[k], step_dt)
        stage, terminal = _waypoint_costs(ref_xy, ref_v, wp_steps, self._config)
        plan = self.solve(x0, u_init, stage, terminal, dt=step_dt)
        wps = tuple((step, wx, wy, float(ref_v[step])) for step, (wx, wy) in wp_steps.items())
        return TrajectoryPlan(
            plan.dt,
            plan.states,
            plan.controls,
            plan.gains,
            plan.params,
            plan.cost,
            plan.iterations,
            waypoints=wps,
        )
