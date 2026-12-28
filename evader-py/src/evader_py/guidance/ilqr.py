"""Lean iLQR trajectory optimizer, global plan manager, and async LQR tracker for ``Rover``."""

from __future__ import annotations

import math
import threading
from collections.abc import Callable, Sequence
from dataclasses import dataclass, fields

import numpy as np

from evader_py.guidance.playback import KTurnController
from evader_py.vehicles.rover import (
    IPITCH,
    IROLL,
    ISTEER,
    IV,
    IV_LAG,
    IX,
    IY,
    IYAW,
    MAX_TAN_STEER_RAD,
    NU,
    NX,
    STEER_BLEND_SPEED_MPS,
    STEER_BLEND_STICK,
    Rover,
    RoverParams,
    smooth_deadzone,
    wrap_pi,
)

# Stage cost callable: (k, x, u) -> (cost, lx, lu, lxx, luu, lux)
StageCostFn = Callable[
    [int, np.ndarray, np.ndarray],
    tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray],
]
# Terminal cost callable: (x) -> (cost, lx, lxx)
TerminalCostFn = Callable[[np.ndarray], tuple[float, np.ndarray, np.ndarray]]


@dataclass(frozen=True)
class IlqrConfig:
    """Cost weights, solver limits, and tracker thresholds for ``RoverPlanner`` / ``PlanTracker``."""

    # Planner solver
    dt: float = 0.1
    global_dt: float = 0.4
    max_iterations: int = 35

    # Waypoint planning costs
    q_pos: float = 1.0
    q_wp: float = 20.0
    q_v: float = 0.5
    r_steer: float = 0.1
    r_throttle: float = 0.05
    q_term_pos: float = 50.0
    q_term_v: float = 1.0

    # Local tracking costs
    track_q_pos: float = 10.0
    track_q_yaw: float = 2.0
    track_q_v: float = 1.0
    track_r_steer: float = 0.1
    track_r_throttle: float = 0.05
    track_q_term_pos: float = 30.0
    track_q_term_yaw: float = 5.0
    track_q_term_v: float = 2.0

    # Tracker horizons and orthogonal progress / drift replan thresholds
    arrival_radius_m: float = 0.75
    search_window: int = 25
    horizon_steps: int = 20
    replan_stride: int = 5
    local_max_iterations: int = 8
    global_horizon_steps: int = 25
    global_replan_stride: int = 8
    global_max_iterations: int = 25
    local_replan_pos_m: float = 0.35
    local_replan_yaw_rad: float = 0.3
    global_replan_pos_m: float = 1.5
    global_replan_yaw_rad: float = 1.2
    global_replan_cooldown_steps: int = 15
    replan_max_pos_std_m: float = 0.5
    replan_max_yaw_std_rad: float = 0.35

    def __post_init__(self) -> None:
        """Validate that all weights, limits, and thresholds are finite and in range."""
        pos_floats = (
            "dt",
            "global_dt",
            "r_steer",
            "r_throttle",
            "track_r_steer",
            "track_r_throttle",
            "arrival_radius_m",
        )
        nonneg_floats = (
            "q_pos",
            "q_wp",
            "q_v",
            "q_term_pos",
            "q_term_v",
            "track_q_pos",
            "track_q_yaw",
            "track_q_v",
            "track_q_term_pos",
            "track_q_term_yaw",
            "track_q_term_v",
            "local_replan_pos_m",
            "local_replan_yaw_rad",
            "global_replan_pos_m",
            "global_replan_yaw_rad",
            "replan_max_pos_std_m",
            "replan_max_yaw_std_rad",
        )
        pos_ints = (
            "max_iterations",
            "search_window",
            "horizon_steps",
            "replan_stride",
            "local_max_iterations",
            "global_horizon_steps",
            "global_replan_stride",
            "global_max_iterations",
        )
        for name in pos_floats:
            val = float(getattr(self, name))
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f"ilqr.{name} must be finite and positive")
        for name in nonneg_floats:
            val = float(getattr(self, name))
            if not math.isfinite(val) or val < 0.0:
                raise ValueError(f"ilqr.{name} must be finite and non-negative")
        for name in pos_ints:
            if int(getattr(self, name)) < 1:
                raise ValueError(f"ilqr.{name} must be >= 1")
        if int(self.global_replan_cooldown_steps) < 0:
            raise ValueError("ilqr.global_replan_cooldown_steps must be >= 0")

    def as_dict(self) -> dict[str, float | int]:
        """Return parameter name -> value mapping for ROS parameter declaration."""
        return {f.name: getattr(self, f.name) for f in fields(self)}


@dataclass(frozen=True)
class TrajectoryPlan:
    """Optimized rover trajectory, stick controls, and local iLQR gains."""

    dt: float
    states: np.ndarray
    controls: np.ndarray
    gains: np.ndarray
    params: RoverParams
    cost: float
    iterations: int
    waypoints: tuple[tuple[int, float, float, float], ...] = ()
    reaches_goal: bool = True

    @property
    def times(self) -> np.ndarray:
        """Time vector ``[0, dt, ..., N*dt]``."""
        return np.arange(len(self.states), dtype=float) * self.dt

    def cmd_vel_schedule(self) -> np.ndarray:
        """Body-frame ``[vx_mps, yaw_rate_rad_s]`` along the trajectory."""
        vx = self.states[:, IV]
        steer = np.clip(self.states[:, ISTEER], -MAX_TAN_STEER_RAD, MAX_TAN_STEER_RAD)
        return np.column_stack((vx, vx * np.tan(steer) / self.params.wheelbase_m))


@dataclass(frozen=True)
class PlanStepCommand:
    """One closed-loop tracking command along a ``TrajectoryPlan``."""

    index: int
    course_rad: float
    vx_mps: float
    yaw_rate_rad_s: float
    steer: float
    throttle: float


@dataclass(frozen=True)
class PlanStepDebug:
    """Per-step LQR/iLQR tracking internals recorded by ``PlanTracker``."""

    mode: str
    allow_replan: bool
    global_replanned: bool
    local_replanned: bool
    local_replan_reason: str
    steer_saturated: bool
    throttle_saturated: bool
    plan_index: int
    ref_index: int
    segment_index: int
    segment_sign: float
    next_waypoint: int
    local_cursor: float
    steps_since_global: float
    global_replans: int
    x_meas: np.ndarray
    x_curr: np.ndarray
    ref_x: np.ndarray
    dx: np.ndarray
    global_pos_err_m: float
    global_yaw_err_rad: float
    pos_err_m: float
    along_track_err_m: float
    cross_track_err_m: float
    yaw_err_rad: float
    speed_err_mps: float
    ref_u: np.ndarray
    gain: np.ndarray
    du_fb: np.ndarray
    du_by_state: np.ndarray
    u_raw: np.ndarray
    u_cmd: np.ndarray
    stage_cost_pos: float
    stage_cost_yaw: float
    stage_cost_v: float
    stage_cost_u: float
    stage_cost: float
    global_plan_cost: float
    global_plan_iterations: int
    local_plan_cost: float
    local_plan_iterations: int
    global_replan_reason: str = ""
    solve_inflight: bool = False


def validate_waypoints(
    xs: Sequence[float], ys: Sequence[float], vs: Sequence[float]
) -> tuple[tuple[float, float, float], ...]:
    """Validate non-empty equal-length finite ``(x, y, v)`` waypoints with positive speeds."""
    if not (len(xs) == len(ys) == len(vs)) or len(xs) < 1:
        raise ValueError("waypoints x, y, v must be non-empty and equal length")
    out: list[tuple[float, float, float]] = []
    for xi, yi, vi in zip(xs, ys, vs, strict=True):
        xf, yf, vf = float(xi), float(yi), float(vi)
        if not (math.isfinite(xf) and math.isfinite(yf) and math.isfinite(vf)) or vf <= 0.0:
            raise ValueError("waypoints must be finite and speeds must be positive")
        out.append((xf, yf, vf))
    return tuple(out)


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


def _direction_segments(states: np.ndarray) -> list[tuple[int, int, float]]:
    """Split ``plan.states`` into contiguous forward (+1) / reverse (-1) segments."""
    n = len(states)
    if n < 2:
        return [(0, max(0, n - 1), 1.0)]
    vels = states[:, IV]
    signs = np.where(vels < -0.05, -1.0, np.where(vels > 0.05, 1.0, 0.0))
    last = 1.0
    for i in range(n):
        if signs[i] != 0.0:
            last = float(signs[i])
        else:
            signs[i] = last
    segs: list[tuple[int, int, float]] = []
    start = 0
    for i in range(1, n):
        if signs[i] != signs[start]:
            segs.append((start, i - 1, float(signs[start])))
            start = i
    segs.append((start, n - 1, float(signs[start])))
    return segs


def _sample_plan_state(rover: Rover, plan: TrajectoryPlan, cursor: float) -> np.ndarray:
    """Sample ``plan`` at fractional step ``cursor`` along the exact ZOH RK4 trajectory."""
    n_ctrl = len(plan.controls)
    last_st = len(plan.states) - 1
    c = max(0.0, min(float(cursor), float(last_st)))
    k = int(c)
    frac = c - k
    if k >= n_ctrl or frac <= 1e-9:
        return plan.states[min(k, last_st)].copy()
    return _rk4_step(rover, plan.states[k], plan.controls[k], frac * plan.dt)


def _sample_plan_gain(plan: TrajectoryPlan, cursor: float) -> tuple[np.ndarray, np.ndarray]:
    """Return ``(ref_u, K)`` from ``plan`` at fractional step ``cursor``."""
    m = len(plan.controls)
    c = max(0.0, min(float(cursor), float(m - 1)))
    j = int(c)
    return plan.controls[j].copy(), plan.gains[j].copy()


def _project_cursor(
    states: np.ndarray,
    px: float,
    py: float,
    i0: int,
    i1: int,
    min_cursor: float,
) -> float:
    """Project ``(px, py)`` onto the polyline ``states[i0 : i1 + 1]`` returning fractional cursor."""
    dists = np.hypot(states[i0 : i1 + 1, IX] - px, states[i0 : i1 + 1, IY] - py)
    best_i = i0 + int(np.argmin(dists))
    best_c = float(best_i)
    best_d2 = float(dists[best_i - i0] ** 2)
    for m in (best_i - 1, best_i):
        if m < i0 or m >= i1:
            continue
        vx = float(states[m + 1, IX] - states[m, IX])
        vy = float(states[m + 1, IY] - states[m, IY])
        len2 = vx * vx + vy * vy
        if len2 <= 1e-12:
            continue
        t = max(
            0.0,
            min(1.0, ((px - float(states[m, IX])) * vx + (py - float(states[m, IY])) * vy) / len2),
        )
        qx = float(states[m, IX]) + t * vx
        qy = float(states[m, IY]) + t * vy
        d2 = (px - qx) ** 2 + (py - qy) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_c = float(m) + t
    return max(min_cursor, best_c)


def _resample_local_reference(
    rover: Rover,
    global_plan: TrajectoryPlan,
    g_cursor: float,
    seg_end: int,
    local_dt: float,
    horizon_steps: int,
) -> tuple[np.ndarray, np.ndarray]:
    """Resample a ``horizon_steps`` local reference at ``local_dt`` up to ``seg_end``."""
    n_ctrl = len(global_plan.controls)
    g_end = float(min(seg_end, n_ctrl))
    h = max(1, int(horizon_steps))
    step_ratio = local_dt / global_plan.dt
    ref_states = np.zeros((h + 1, NX), dtype=float)
    ref_controls = np.zeros((h, NU), dtype=float)
    max_k = max(0, min(seg_end - 1, n_ctrl - 1))
    stop_at_end = seg_end < n_ctrl or global_plan.reaches_goal
    end_state = _sample_plan_state(rover, global_plan, g_end)
    if stop_at_end:
        end_state[IV] = 0.0
    end_u = np.zeros(NU, dtype=float) if stop_at_end else global_plan.controls[max_k].copy()

    cur_end = end_state.copy()
    for m in range(h + 1):
        cm = g_cursor + m * step_ratio
        if cm <= g_end:
            ref_states[m] = _sample_plan_state(rover, global_plan, cm)
            if m < h:
                idx_u = min(max_k, max(0, int(cm)))
                ref_controls[m] = global_plan.controls[idx_u]
        else:
            ref_states[m] = cur_end.copy()
            if m < h:
                ref_controls[m] = end_u
                if not stop_at_end:
                    cur_end = _rk4_step(rover, cur_end, end_u, local_dt)
    return ref_states, ref_controls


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


@dataclass(frozen=True)
class _SolveRequest:
    """Immutable snapshot passed to the background or inline iLQR solver."""

    gen: int
    req_time_s: float
    x_req: np.ndarray
    need_global: bool
    global_reason: str
    local_reason: str
    next_wp: int
    mission_waypoints: tuple[tuple[float, float, float], ...]
    global_plan: TrajectoryPlan
    seg_end: int
    seg_sign: float
    g_cursor: float
    warm_controls: np.ndarray | None
    config: IlqrConfig
    params: RoverParams


@dataclass(frozen=True)
class _SolveResult:
    """Completed global/local solve returned to ``PlanTracker``."""

    gen: int
    req_time_s: float
    global_replanned: bool
    global_reason: str
    local_reason: str
    next_wp: int
    global_plan: TrajectoryPlan | None
    local_plan: TrajectoryPlan


def _execute_solve(req: _SolveRequest) -> _SolveResult:
    """Run global (if requested) chained into local iLQR without touching tracker state."""
    cfg = req.config
    rover = Rover(req.params)
    g_plan = req.global_plan
    g_replanned = False
    g_cursor = req.g_cursor
    seg_end = req.seg_end
    seg_sign = req.seg_sign

    if req.need_global and req.next_wp < len(req.mission_waypoints):
        rem = req.mission_waypoints[req.next_wp :]
        g_planner = RoverPlanner(
            req.params,
            dt=cfg.global_dt,
            max_iterations=cfg.global_max_iterations,
            config=cfg,
        )
        g_plan = g_planner.plan_waypoints(
            req.x_req,
            [w[0] for w in rem],
            [w[1] for w in rem],
            [w[2] for w in rem],
            dt=cfg.global_dt,
            max_steps=cfg.global_horizon_steps,
        )
        g_replanned = True
        g_cursor = 0.0
        segs = _direction_segments(g_plan.states)
        seg_end = segs[0][1]
        seg_sign = segs[0][2]

    ref_states, ref_controls = _resample_local_reference(
        rover, g_plan, g_cursor, seg_end, cfg.dt, cfg.horizon_steps
    )
    u_init = ref_controls.copy()
    if not g_replanned and req.warm_controls is not None and len(req.warm_controls) > 0:
        n_copy = min(len(u_init), len(req.warm_controls))
        u_init[:n_copy] = req.warm_controls[:n_copy]
    if float(np.max(np.abs(u_init[:, 1]))) < 0.05 and abs(float(req.x_req[IV])) < 0.1:
        u_init[:, 1] = 0.25 * seg_sign

    l_planner = RoverPlanner(
        req.params, dt=cfg.dt, max_iterations=cfg.local_max_iterations, config=cfg
    )
    stage, terminal = _tracking_costs(ref_states, ref_controls, cfg)
    l_plan = l_planner.solve(req.x_req, u_init, stage, terminal, dt=cfg.dt)
    return _SolveResult(
        gen=req.gen,
        req_time_s=req.req_time_s,
        global_replanned=g_replanned,
        global_reason=req.global_reason if g_replanned else "",
        local_reason="global" if g_replanned and not req.local_reason else req.local_reason,
        next_wp=req.next_wp,
        global_plan=g_plan if g_replanned else None,
        local_plan=l_plan,
    )


class _AsyncSolveWorker:
    """Single-thread latest-wins background solver chaining global -> local plans."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._cv = threading.Condition(self._lock)
        self._pending: _SolveRequest | None = None
        self._completed: _SolveResult | None = None
        self._busy = False
        self._inflight_global = False
        self._closed = False
        self._thread = threading.Thread(target=self._loop, name="evader_ilqr_solver", daemon=True)
        self._thread.start()

    @property
    def busy(self) -> bool:
        """True while a solve is executing or queued."""
        with self._lock:
            return self._busy or self._pending is not None

    @property
    def inflight_global(self) -> bool:
        """True while a global solve is executing or queued."""
        with self._lock:
            return self._inflight_global or (
                self._pending is not None and self._pending.need_global
            )

    def submit(self, req: _SolveRequest) -> None:
        """Queue ``req`` without blocking, superseding any unstarted request."""
        with self._cv:
            if self._closed:
                return
            self._pending = req
            self._cv.notify()

    def poll(self) -> _SolveResult | None:
        """Pop the latest completed solve result if ready, else None."""
        with self._lock:
            res, self._completed = self._completed, None
            return res

    def close(self, timeout_s: float = 1.0) -> None:
        """Stop the background worker thread and join cleanly."""
        with self._cv:
            if self._closed:
                return
            self._closed = True
            self._pending = None
            self._cv.notify_all()
        self._thread.join(timeout=timeout_s)

    def _loop(self) -> None:
        while True:
            with self._cv:
                while self._pending is None and not self._closed:
                    self._cv.wait()
                if self._closed:
                    return
                req, self._pending = self._pending, None
                assert req is not None
                self._busy = True
                self._inflight_global = req.need_global
            res = _execute_solve(req)
            with self._lock:
                self._busy = False
                self._inflight_global = False
                if not self._closed:
                    self._completed = res


class EvaderGlobalPlanner:
    """Mission waypoint progress and bounded coarse-dt global trajectory manager."""

    def __init__(
        self,
        waypoints_x: Sequence[float],
        waypoints_y: Sequence[float],
        waypoints_v: Sequence[float],
        params: RoverParams | None = None,
        *,
        config: IlqrConfig | None = None,
    ) -> None:
        """Store validated mission waypoints and configure the coarse global solver."""
        self.waypoints = validate_waypoints(waypoints_x, waypoints_y, waypoints_v)
        self._config = config or IlqrConfig()
        self._params = params or RoverParams()
        self._planner = RoverPlanner(
            self._params,
            dt=self._config.global_dt,
            max_iterations=self._config.global_max_iterations,
            config=self._config,
        )

    @property
    def params(self) -> RoverParams:
        """Active rover model parameters."""
        return self._params

    @property
    def config(self) -> IlqrConfig:
        """Active iLQR configuration."""
        return self._config

    def update_params(self, params: RoverParams) -> None:
        """Update rover model parameters."""
        self._params = params
        self._planner.update_params(params)

    def update_config(self, config: IlqrConfig) -> None:
        """Update iLQR solver configuration."""
        self._config = config
        self._planner = RoverPlanner(
            self._params,
            dt=config.global_dt,
            max_iterations=config.global_max_iterations,
            config=config,
        )

    def solve_window(self, x0: np.ndarray, next_wp: int = 0) -> TrajectoryPlan:
        """Solve one bounded coarse-dt global trajectory window from ``x0`` and ``next_wp``."""
        rem = self.waypoints[max(0, min(int(next_wp), len(self.waypoints) - 1)) :]
        return self._planner.plan_waypoints(
            x0,
            [w[0] for w in rem],
            [w[1] for w in rem],
            [w[2] for w in rem],
            dt=self._config.global_dt,
            max_steps=self._config.global_horizon_steps,
        )


class PlanTracker:
    """20 Hz LQR controller tracking a fine local plan backed by a coarse global window."""

    def __init__(  # noqa: PLR0913
        self,
        plan: TrajectoryPlan,
        *,
        config: IlqrConfig | None = None,
        waypoints: Sequence[tuple[float, float, float]] | None = None,
        async_solve: bool = False,
        arrival_radius_m: float | None = None,
        search_window: int | None = None,
        horizon_steps: int | None = None,
        replan_stride: int | None = None,
        global_replan_pos_m: float | None = None,
        global_replan_yaw_rad: float | None = None,
        global_replan_cooldown_steps: int | None = None,
    ) -> None:
        """Initialize the 20 Hz controller from an initial global ``plan`` and optional worker."""
        cfg = config or IlqrConfig()
        self.plan = plan
        self._config = cfg
        self._rover = Rover(plan.params)
        self._async_solve = bool(async_solve)
        self._worker: _AsyncSolveWorker | None = _AsyncSolveWorker() if self._async_solve else None
        if waypoints is not None:
            self._mission_waypoints = tuple(
                (float(w[0]), float(w[1]), float(w[2])) for w in waypoints
            )
        else:
            self._mission_waypoints = tuple(
                (float(w[1]), float(w[2]), float(w[3])) for w in plan.waypoints
            )
        self._apply_thresholds(
            cfg,
            arrival_radius_m=arrival_radius_m,
            search_window=search_window,
            horizon_steps=horizon_steps,
            replan_stride=replan_stride,
            global_replan_pos_m=global_replan_pos_m,
            global_replan_yaw_rad=global_replan_yaw_rad,
            global_replan_cooldown_steps=global_replan_cooldown_steps,
        )
        self._steps_since_global = float(self._global_replan_cooldown)
        self.global_replans = 0
        self._segments = _direction_segments(plan.states)
        self._seg = 0
        self._idx = 0
        self._cursor = 0.0
        self._g_replan_anchor = 0.0
        self._plan_wp_offset = 0
        self._next_wp = 0
        self._gen = 0
        self._clock_s = 0.0
        self._local: TrajectoryPlan | None = None
        self._local_cursor = 0.0
        self._pending_swap_flags: tuple[bool, str, bool, str] | None = None
        self._last_u = np.zeros(NU, dtype=float)
        self._est_steer = float(plan.states[0, ISTEER])
        self._est_v_lag = float(plan.states[0, IV_LAG])
        self.last_debug: PlanStepDebug | None = None

    @classmethod
    def from_waypoints(
        cls,
        x0: np.ndarray,
        xs: Sequence[float],
        ys: Sequence[float],
        vs: Sequence[float],
        params: RoverParams | None = None,
        *,
        config: IlqrConfig | None = None,
        async_solve: bool = False,
    ) -> PlanTracker:
        """Seed a bounded coarse global window + initial local plan and return a ``PlanTracker``."""
        cfg = config or IlqrConfig()
        gm = EvaderGlobalPlanner(xs, ys, vs, params=params, config=cfg)
        g_plan = gm.solve_window(x0, next_wp=0)
        tracker = cls(g_plan, config=cfg, waypoints=gm.waypoints, async_solve=async_solve)
        segs = tracker._segments
        res = _execute_solve(
            _SolveRequest(
                gen=0,
                req_time_s=0.0,
                x_req=np.asarray(x0, dtype=float).copy(),
                need_global=False,
                global_reason="",
                local_reason="init",
                next_wp=0,
                mission_waypoints=gm.waypoints,
                global_plan=g_plan,
                seg_end=segs[0][1],
                seg_sign=segs[0][2],
                g_cursor=0.0,
                warm_controls=None,
                config=cfg,
                params=g_plan.params,
            )
        )
        tracker._local = res.local_plan
        tracker._local_cursor = 0.0
        return tracker

    def _apply_thresholds(
        self,
        cfg: IlqrConfig,
        *,
        arrival_radius_m: float | None = None,
        search_window: int | None = None,
        horizon_steps: int | None = None,
        replan_stride: int | None = None,
        global_replan_pos_m: float | None = None,
        global_replan_yaw_rad: float | None = None,
        global_replan_cooldown_steps: int | None = None,
    ) -> None:
        self._arrival_radius_m = float(
            cfg.arrival_radius_m if arrival_radius_m is None else arrival_radius_m
        )
        self._search_window = int(cfg.search_window if search_window is None else search_window)
        self._horizon_steps = int(cfg.horizon_steps if horizon_steps is None else horizon_steps)
        self._replan_stride = int(cfg.replan_stride if replan_stride is None else replan_stride)
        self._global_replan_stride = int(cfg.global_replan_stride)
        self._local_replan_pos_m = float(cfg.local_replan_pos_m)
        self._local_replan_yaw_rad = float(cfg.local_replan_yaw_rad)
        self._global_replan_pos_m = float(
            cfg.global_replan_pos_m if global_replan_pos_m is None else global_replan_pos_m
        )
        self._global_replan_yaw_rad = float(
            cfg.global_replan_yaw_rad if global_replan_yaw_rad is None else global_replan_yaw_rad
        )
        self._global_replan_cooldown = int(
            cfg.global_replan_cooldown_steps
            if global_replan_cooldown_steps is None
            else global_replan_cooldown_steps
        )

    def update_config(self, config: IlqrConfig) -> None:
        """Apply updated tracker/planner parameters atomically."""
        self._config = config
        self._apply_thresholds(config)
        self._gen += 1
        self._local = None

    def close(self) -> None:
        """Shut down the background solver thread if running."""
        if self._worker is not None:
            self._worker.close()
            self._worker = None

    @property
    def index(self) -> int:
        """Current tracked index along ``plan.states``."""
        return self._idx

    @property
    def local_plan(self) -> TrajectoryPlan | None:
        """Active fine-dt local trajectory plan, if available."""
        return self._local

    def _global_search_steps(self) -> int:
        """Search window converted from ``search_window * config.dt`` into ``self.plan.dt`` steps."""
        window_s = self._search_window * self._config.dt
        return max(2, math.ceil(window_s / max(self.plan.dt, 1e-3)))

    def _global_cooldown_ready(self) -> bool:
        """True once elapsed time since last global replan meets the configured cooldown."""
        cooldown_s = self._global_replan_cooldown * self._config.dt
        return (self._steps_since_global * self.plan.dt) >= cooldown_s - 1e-9

    def _to_command(self, k: int, u: np.ndarray, state: np.ndarray) -> PlanStepCommand:
        """Convert rover stick command ``u`` at ``state`` to body-frame ``(vx, yaw_rate)``."""
        p = self.plan.params
        vx = float(p.top_speed_mps * u[1])
        s_dot = float(self._rover.dynamics(state, u)[ISTEER])
        dt_cmd = self._local.dt if self._local is not None else self.plan.dt
        steer_mid = max(
            -MAX_TAN_STEER_RAD,
            min(MAX_TAN_STEER_RAD, float(state[ISTEER]) + 0.5 * s_dot * dt_cmd),
        )
        yaw_rate = float(state[IV]) * math.tan(steer_mid) / p.wheelbase_m
        k_clamped = max(0, min(k, len(self.plan.states) - 1))
        return PlanStepCommand(
            index=k_clamped,
            course_rad=float(self.plan.states[k_clamped, IYAW]),
            vx_mps=vx,
            yaw_rate_rad_s=yaw_rate,
            steer=float(u[0]),
            throttle=float(u[1]),
        )

    def _advance_waypoints(self, px: float, py: float, g_pos_err: float) -> None:
        """Advance mission waypoint progress by arrival radius or tracked global step."""
        n_wps = len(self._mission_waypoints)
        while self._next_wp < n_wps:
            wx, wy, _ = self._mission_waypoints[self._next_wp]
            if math.hypot(wx - px, wy - py) <= self._arrival_radius_m:
                # Keep final waypoint open until the rover is near the end of the final segment.
                if self._next_wp == n_wps - 1 and not self._near_final_end():
                    break
                self._next_wp += 1
            else:
                break
        if g_pos_err <= self._global_replan_pos_m:
            for local_i, (wp_step, _wx, _wy, _wv) in enumerate(self.plan.waypoints):
                mission_i = self._plan_wp_offset + local_i
                if mission_i < n_wps - 1 and mission_i >= self._next_wp and self._idx > wp_step:
                    self._next_wp = mission_i + 1

    def _near_final_end(self) -> bool:
        if not self.plan.reaches_goal or self._seg + 1 < len(self._segments):
            return False
        seg_end = self._segments[self._seg][1]
        return self._idx + self._global_search_steps() >= seg_end

    def _advance_segment(self, px: float, py: float) -> bool:
        """Project onto active global segment and advance across cusps; False when goal reached."""
        states = self.plan.states
        g_search = self._global_search_steps()
        if self._seg >= len(self._segments):
            return False
        seg_start, seg_end, _sign = self._segments[self._seg]
        step_win = (
            min(g_search, max(2, (seg_end - seg_start) // 2))
            if len(self._segments) > 1
            else g_search
        )
        i0 = max(self._idx, seg_start)
        i1 = min(seg_end, i0 + step_win)
        self._cursor = _project_cursor(states, px, py, i0, i1, max(float(seg_start), self._cursor))
        self._idx = min(seg_end, int(self._cursor))

        end_dist = math.hypot(float(states[seg_end, IX]) - px, float(states[seg_end, IY]) - py)
        at_seg_tail = self._idx + g_search >= seg_end and end_dist <= self._arrival_radius_m
        if at_seg_tail:
            if self._seg + 1 < len(self._segments):
                self._seg += 1
                self._gen += 1
                self._local = None
                self._idx = self._segments[self._seg][0]
                self._cursor = float(self._idx)
                self._g_replan_anchor = self._cursor
                return True
            if self.plan.reaches_goal:
                if self._mission_waypoints:
                    gx, gy, _ = self._mission_waypoints[-1]
                    plan_err = math.hypot(
                        gx - float(states[seg_end, IX]), gy - float(states[seg_end, IY])
                    )
                    if math.hypot(gx - px, gy - py) > max(self._arrival_radius_m, plan_err + 0.15):
                        return True
                return False
        return True

    def _check_global_replan(self, g_pos_err: float, g_yaw_err: float) -> str:
        """Return orthogonal global replan trigger (``pos_err``, ``yaw_err``, ``stride``, or ``""``)."""
        if not self._mission_waypoints or self._next_wp >= len(self._mission_waypoints):
            return ""
        if self._global_cooldown_ready():
            if g_pos_err > self._global_replan_pos_m:
                return "pos_err"
            if g_yaw_err > self._global_replan_yaw_rad:
                return "yaw_err"
        if not self.plan.reaches_goal:
            progressed = self._cursor - self._g_replan_anchor
            rem_steps = len(self.plan.controls) - self._cursor
            if progressed >= self._global_replan_stride or rem_steps <= max(
                2.0, 0.25 * len(self.plan.controls)
            ):
                return "stride"
        return ""

    def _check_local_replan(self, px: float, py: float, pyaw: float) -> str:
        """Return orthogonal local replan trigger (``none``, ``stride``, ``pos_err``, ``yaw_err``)."""
        if self._local is None:
            return "none"
        m = len(self._local.controls)
        if self._local_cursor >= float(min(self._replan_stride, m)):
            return "stride"
        ref = _sample_plan_state(self._rover, self._local, self._local_cursor)
        if math.hypot(px - float(ref[IX]), py - float(ref[IY])) > self._local_replan_pos_m:
            return "pos_err"
        if abs(float(wrap_pi(pyaw - float(ref[IYAW])))) > self._local_replan_yaw_rad:
            return "yaw_err"
        return ""

    def _warm_local_tail(self) -> np.ndarray | None:
        """Return remaining controls of ``self._local`` from ``int(self._local_cursor)``."""
        if self._local is None:
            return None
        j = int(self._local_cursor)
        if j >= len(self._local.controls):
            return None
        return self._local.controls[j:].copy()

    def _apply_solve_result(self, res: _SolveResult, t_now: float) -> tuple[bool, str, bool, str]:
        """Atomically install ``res`` and fast-forward cursors by ``t_now - res.req_time_s``."""
        if res.gen != self._gen:
            return False, "", False, ""
        lag_s = max(0.0, t_now - res.req_time_s)
        g_rep = False
        if res.global_replanned and res.global_plan is not None:
            self.plan = res.global_plan
            self._plan_wp_offset = res.next_wp
            self._next_wp = max(self._next_wp, res.next_wp)
            self._segments = _direction_segments(self.plan.states)
            self._seg = 0
            self._cursor = min(float(len(self.plan.controls)), lag_s / self.plan.dt)
            self._idx = min(len(self.plan.states) - 1, int(self._cursor))
            self._g_replan_anchor = 0.0
            if res.global_reason in ("pos_err", "yaw_err"):
                self._steps_since_global = lag_s / self.plan.dt
            self.global_replans += 1
            g_rep = True
        self._local = res.local_plan
        self._local_cursor = lag_s / res.local_plan.dt
        return g_rep, res.global_reason, True, res.local_reason

    def _dispatch_replan(
        self,
        t_now: float,
        x_curr: np.ndarray,
        g_reason: str,
        l_reason: str,
    ) -> tuple[bool, str, bool, str]:
        """Execute inline or submit asynchronously when a global or local trigger fires."""
        need_global = bool(g_reason)
        if not need_global and not l_reason:
            return False, "", False, ""
        _seg_start, seg_end, seg_sign = self._segments[self._seg]
        warm = self._warm_local_tail() if (not need_global and l_reason == "stride") else None
        req = _SolveRequest(
            gen=self._gen,
            req_time_s=t_now,
            x_req=x_curr.copy(),
            need_global=need_global,
            global_reason=g_reason,
            local_reason=l_reason,
            next_wp=self._next_wp,
            mission_waypoints=self._mission_waypoints,
            global_plan=self.plan,
            seg_end=seg_end,
            seg_sign=seg_sign,
            g_cursor=self._cursor,
            warm_controls=warm,
            config=self._config,
            params=self.plan.params,
        )
        if self._worker is None:
            res = _execute_solve(req)
            return self._apply_solve_result(res, t_now)

        if (need_global and not self._worker.inflight_global) or (
            not need_global and not self._worker.busy
        ):
            self._worker.submit(req)
        return False, "", False, ""

    def _record_debug(  # noqa: PLR0913
        self,
        *,
        mode: str,
        allow_replan: bool,
        global_replanned: bool,
        global_replan_reason: str,
        local_replanned: bool,
        local_replan_reason: str,
        solve_inflight: bool,
        steer_saturated: bool,
        throttle_saturated: bool,
        k: int,
        k_ref: int,
        seg_sign: float,
        x_meas: np.ndarray,
        x_curr: np.ndarray,
        ref_x: np.ndarray,
        active_dx: np.ndarray,
        g_pos_err: float,
        g_yaw_err: float,
        ref_u: np.ndarray,
        gain: np.ndarray,
        du_fb: np.ndarray,
        u_raw: np.ndarray,
        u: np.ndarray,
    ) -> None:
        """Store a frozen ``PlanStepDebug`` snapshot on ``self.last_debug``."""
        c_pos, c_yaw, c_v, c_u = _stage_cost_breakdown(active_dx, u - ref_u, self._config)
        cy, sy = math.cos(float(ref_x[IYAW])), math.sin(float(ref_x[IYAW]))
        self.last_debug = PlanStepDebug(
            mode=mode,
            allow_replan=allow_replan,
            global_replanned=global_replanned,
            local_replanned=local_replanned,
            local_replan_reason=local_replan_reason,
            steer_saturated=steer_saturated,
            throttle_saturated=throttle_saturated,
            plan_index=k,
            ref_index=k_ref,
            segment_index=self._seg,
            segment_sign=float(seg_sign),
            next_waypoint=self._next_wp,
            local_cursor=float(self._local_cursor),
            steps_since_global=float(self._steps_since_global),
            global_replans=self.global_replans,
            x_meas=x_meas.copy(),
            x_curr=x_curr.copy(),
            ref_x=ref_x.copy(),
            dx=active_dx.copy(),
            global_pos_err_m=float(g_pos_err),
            global_yaw_err_rad=float(g_yaw_err),
            pos_err_m=math.hypot(float(active_dx[IX]), float(active_dx[IY])),
            along_track_err_m=cy * float(active_dx[IX]) + sy * float(active_dx[IY]),
            cross_track_err_m=-sy * float(active_dx[IX]) + cy * float(active_dx[IY]),
            yaw_err_rad=float(active_dx[IYAW]),
            speed_err_mps=float(active_dx[IV]),
            ref_u=ref_u.copy(),
            gain=gain.copy(),
            du_fb=du_fb.copy(),
            du_by_state=(gain * active_dx[None, :]).copy(),
            u_raw=u_raw.copy(),
            u_cmd=u.copy(),
            stage_cost_pos=c_pos,
            stage_cost_yaw=c_yaw,
            stage_cost_v=c_v,
            stage_cost_u=c_u,
            stage_cost=c_pos + c_yaw + c_v + c_u,
            global_plan_cost=float(self.plan.cost),
            global_plan_iterations=int(self.plan.iterations),
            local_plan_cost=float(self._local.cost) if self._local is not None else math.nan,
            local_plan_iterations=int(self._local.iterations) if self._local is not None else 0,
            global_replan_reason=global_replan_reason,
            solve_inflight=solve_inflight,
        )

    def step(
        self,
        x: float,
        y: float,
        yaw_rad: float,
        speed_mps: float,
        dt_s: float | None = None,
        *,
        lead_s: float = 0.0,
        allow_replan: bool = True,
        now_s: float | None = None,
    ) -> PlanStepCommand | None:
        """Evaluate 20 Hz LQR feedback on the active local plan without blocking on solves."""
        step_dt = self._config.dt if dt_s is None else max(0.0, float(dt_s))
        self._clock_s += step_dt
        t_now = self._clock_s if now_s is None else float(now_s)

        g_rep, g_reason, l_rep, l_reason = False, "", False, ""
        if self._worker is not None:
            completed = self._worker.poll()
            if completed is not None:
                g_rep, g_reason, l_rep, l_reason = self._apply_solve_result(completed, t_now)

        x_meas = np.zeros(NX, dtype=float)
        x_meas[IX], x_meas[IY], x_meas[IYAW], x_meas[IV] = x, y, yaw_rad, speed_mps
        x_meas[ISTEER], x_meas[IV_LAG] = self._est_steer, self._est_v_lag
        x_curr = (
            _rk4_step(self._rover, x_meas, self._last_u, float(lead_s)) if lead_s > 0.0 else x_meas
        )
        px, py, pyaw = float(x_curr[IX]), float(x_curr[IY]), float(x_curr[IYAW])

        if not self._advance_segment(px, py):
            return None

        self._steps_since_global += step_dt / self.plan.dt
        g_ref = _sample_plan_state(self._rover, self.plan, self._cursor)
        g_pos_err = math.hypot(px - float(g_ref[IX]), py - float(g_ref[IY]))
        g_yaw_err = abs(float(wrap_pi(pyaw - float(g_ref[IYAW]))))
        self._advance_waypoints(px, py, g_pos_err)

        if allow_replan:
            trig_g = self._check_global_replan(g_pos_err, g_yaw_err)
            trig_l = "global" if trig_g else self._check_local_replan(px, py, pyaw)
            ig, igr, il, ilr = self._dispatch_replan(t_now, x_curr, trig_g, trig_l)
            if ig or il:
                g_rep, g_reason, l_rep, l_reason = ig, igr, il, ilr
                if g_rep:
                    g_ref = _sample_plan_state(self._rover, self.plan, self._cursor)
                    g_pos_err = math.hypot(px - float(g_ref[IX]), py - float(g_ref[IY]))
                    g_yaw_err = abs(float(wrap_pi(pyaw - float(g_ref[IYAW]))))

        return self._compute_feedback(
            step_dt=step_dt,
            allow_replan=allow_replan,
            g_rep=g_rep,
            g_reason=g_reason,
            l_rep=l_rep,
            l_reason=l_reason,
            x_meas=x_meas,
            x_curr=x_curr,
            g_pos_err=g_pos_err,
            g_yaw_err=g_yaw_err,
        )

    def _compute_feedback(  # noqa: PLR0913
        self,
        *,
        step_dt: float,
        allow_replan: bool,
        g_rep: bool,
        g_reason: str,
        l_rep: bool,
        l_reason: str,
        x_meas: np.ndarray,
        x_curr: np.ndarray,
        g_pos_err: float,
        g_yaw_err: float,
    ) -> PlanStepCommand:
        _seg_start, seg_end, seg_sign = self._segments[self._seg]
        k = min(self._idx, len(self.plan.controls) - 1)
        k_ref = min(k + 1, seg_end, len(self.plan.controls) - 1)

        if self._local is not None and self._local_cursor < float(len(self._local.controls)):
            mode = "local_ilqr"
            ref_x = _sample_plan_state(self._rover, self._local, self._local_cursor)
            ref_u, gain = _sample_plan_gain(self._local, self._local_cursor)
            self._local_cursor += step_dt / self._local.dt
        else:
            mode = "global_fb"
            c_fb = min(float(seg_end), self._cursor + step_dt / self.plan.dt)
            ref_x = _sample_plan_state(self._rover, self.plan, c_fb)
            ref_u, gain = _sample_plan_gain(self.plan, c_fb)

        active_dx = x_curr - ref_x
        active_dx[IYAW] = float(wrap_pi(active_dx[IYAW]))
        du_fb = gain @ active_dx
        u_raw = ref_u + du_fb
        u = self._rover.clip_input(u_raw)
        steer_sat = abs(float(u_raw[0])) > 1.0
        thr_sat = float(u_raw[1]) != float(u[1])
        inflight = self._worker.busy if self._worker is not None else False

        self._record_debug(
            mode=mode,
            allow_replan=allow_replan,
            global_replanned=g_rep,
            global_replan_reason=g_reason,
            local_replanned=l_rep,
            local_replan_reason=l_reason,
            solve_inflight=inflight,
            steer_saturated=steer_sat,
            throttle_saturated=thr_sat,
            k=k,
            k_ref=k_ref,
            seg_sign=seg_sign,
            x_meas=x_meas,
            x_curr=x_curr,
            ref_x=ref_x,
            active_dx=active_dx,
            g_pos_err=g_pos_err,
            g_yaw_err=g_yaw_err,
            ref_u=ref_u,
            gain=gain,
            du_fb=du_fb,
            u_raw=u_raw,
            u=u,
        )

        self._last_u = u.copy()
        if step_dt > 0.0:
            x_adv = _rk4_step(self._rover, x_meas, u, step_dt)
            self._est_steer = float(x_adv[ISTEER])
            self._est_v_lag = float(x_adv[IV_LAG])
        return self._to_command(k, u, x_curr)

    def step_open_loop(self, dt_s: float) -> PlanStepCommand | None:
        """Advance along the nominal feedforward (``dx = 0``) when visual lock is lost."""
        self._gen += 1
        self._local = None
        step_dt = max(0.0, float(dt_s))
        self._clock_s += step_dt
        n = len(self.plan.controls)
        dt_steps = step_dt / self.plan.dt
        self._steps_since_global += dt_steps
        self._cursor += dt_steps
        k = int(self._cursor)
        if k >= n:
            if not self.plan.reaches_goal and self._next_wp < len(self._mission_waypoints):
                rem = self._mission_waypoints[self._next_wp :]
                gp = RoverPlanner(
                    self.plan.params,
                    dt=self._config.global_dt,
                    max_iterations=self._config.global_max_iterations,
                    config=self._config,
                )
                self.plan = gp.plan_waypoints(
                    self.plan.states[-1],
                    [w[0] for w in rem],
                    [w[1] for w in rem],
                    [w[2] for w in rem],
                    dt=self._config.global_dt,
                    max_steps=self._config.global_horizon_steps,
                )
                self._segments = _direction_segments(self.plan.states)
                self._seg = 0
                self._cursor = 0.0
                self._g_replan_anchor = 0.0
                k = 0
                n = len(self.plan.controls)
            else:
                self._idx = n
                return None
        self._idx = k
        while self._seg + 1 < len(self._segments) and k > self._segments[self._seg][1]:
            self._seg += 1
        u = self.plan.controls[k]
        s = _sample_plan_state(self._rover, self.plan, self._cursor)
        zero_x = np.zeros(NX, dtype=float)
        zero_u = np.zeros(NU, dtype=float)
        zero_k = np.zeros((NU, NX), dtype=float)
        self.last_debug = PlanStepDebug(
            mode="open_loop",
            allow_replan=False,
            global_replanned=False,
            local_replanned=False,
            local_replan_reason="",
            steer_saturated=False,
            throttle_saturated=False,
            plan_index=k,
            ref_index=k,
            segment_index=self._seg,
            segment_sign=float(self._segments[self._seg][2]),
            next_waypoint=self._next_wp,
            local_cursor=0.0,
            steps_since_global=float(self._steps_since_global),
            global_replans=self.global_replans,
            x_meas=s.copy(),
            x_curr=s.copy(),
            ref_x=s.copy(),
            dx=zero_x,
            global_pos_err_m=0.0,
            global_yaw_err_rad=0.0,
            pos_err_m=0.0,
            along_track_err_m=0.0,
            cross_track_err_m=0.0,
            yaw_err_rad=0.0,
            speed_err_mps=0.0,
            ref_u=u.copy(),
            gain=zero_k,
            du_fb=zero_u,
            du_by_state=zero_k.copy(),
            u_raw=u.copy(),
            u_cmd=u.copy(),
            stage_cost_pos=0.0,
            stage_cost_yaw=0.0,
            stage_cost_v=0.0,
            stage_cost_u=0.0,
            stage_cost=0.0,
            global_plan_cost=float(self.plan.cost),
            global_plan_iterations=int(self.plan.iterations),
            local_plan_cost=math.nan,
            local_plan_iterations=0,
            global_replan_reason="",
            solve_inflight=False,
        )
        self._last_u = u.copy()
        self._est_steer = float(s[ISTEER])
        self._est_v_lag = float(s[IV_LAG])
        return self._to_command(k, u, s)


def _rk4_step(rover: Rover, x: np.ndarray, u: np.ndarray, dt: float) -> np.ndarray:
    """Sub-stepped RK4 step of ``Rover.dynamics`` using scalar math for speed."""
    p = rover.params
    u0 = float(min(1.0, max(-1.0, u[0])))
    u1 = float(min(1.0, max(-1.0 if p.reverse else 0.0, u[1])))
    inv_tau_s, inv_tau_v, inv_l = (
        1.0 / p.steer_time_constant_s,
        1.0 / p.speed_time_constant_s,
        1.0 / p.wheelbase_m,
    )
    has_delay = p.speed_delay_s > 0.0
    inv_tau_d = (1.0 / p.speed_delay_s) if has_delay else 0.0
    a_max = p.max_accel_mps2
    s_rate_max = p.steer_rate_max_rad_s
    u0_eff, _ = smooth_deadzone(u0, p.steer_deadzone)
    au = 0.5 * (1.0 + math.tanh(u0_eff / STEER_BLEND_STICK))
    d_fwd = p.max_steer_rad * (
        p.steer_gain_fwd_right + au * (p.steer_gain_fwd_left - p.steer_gain_fwd_right)
    )
    d_rev = p.max_steer_rad * (
        p.steer_gain_rev_right + au * (p.steer_gain_rev_left - p.steer_gain_rev_right)
    )
    has_rev_steer = d_rev != d_fwd
    top_spd = p.top_speed_mps

    px, py, pz = float(x[IX]), float(x[IY]), float(x[2])
    roll, pitch, yaw = float(x[IROLL]), float(x[IPITCH]), float(x[IYAW])
    v, steer, v_lag = float(x[IV]), float(x[ISTEER]), float(x[IV_LAG])
    cp, sp = math.cos(pitch), math.sin(pitch)
    g_sp = 9.80665 * sp

    def deriv(
        yw: float, vel: float, st: float, vl: float
    ) -> tuple[float, float, float, float, float, float, float]:
        se = max(-MAX_TAN_STEER_RAD, min(MAX_TAN_STEER_RAD, st))
        u_v_eff = vl if has_delay else u1
        a_raw = (top_spd * u_v_eff - vel) * inv_tau_v
        a_drv = a_max * math.tanh(a_raw / a_max) if a_max > 0.0 else a_raw
        d_max = (
            (d_rev + 0.5 * (1.0 + math.tanh(vel / STEER_BLEND_SPEED_MPS)) * (d_fwd - d_rev))
            if has_rev_steer
            else d_fwd
        )
        s_raw = (d_max * u0_eff - st) * inv_tau_s
        s_dot = s_rate_max * math.tanh(s_raw / s_rate_max) if s_rate_max > 0.0 else s_raw
        vl_dot = (u1 - vl) * inv_tau_d if has_delay else 0.0
        return (
            vel * cp * math.cos(yw),
            vel * cp * math.sin(yw),
            vel * sp,
            vel * math.tan(se) * inv_l,
            a_drv - g_sp,
            s_dot,
            vl_dot,
        )

    min_tau = min(p.steer_time_constant_s, p.speed_time_constant_s)
    if has_delay:
        min_tau = min(min_tau, p.speed_delay_s)
    n_sub = max(1, math.ceil(dt / max(0.25 * min_tau, 1e-3)))
    h = dt / n_sub
    half_h, sixth_h = 0.5 * h, h / 6.0
    for _ in range(n_sub):
        k1 = deriv(yaw, v, steer, v_lag)
        k2 = deriv(
            yaw + half_h * k1[3],
            v + half_h * k1[4],
            steer + half_h * k1[5],
            v_lag + half_h * k1[6],
        )
        k3 = deriv(
            yaw + half_h * k2[3],
            v + half_h * k2[4],
            steer + half_h * k2[5],
            v_lag + half_h * k2[6],
        )
        k4 = deriv(
            yaw + h * k3[3],
            v + h * k3[4],
            steer + h * k3[5],
            v_lag + h * k3[6],
        )
        px += sixth_h * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0])
        py += sixth_h * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1])
        pz += sixth_h * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2])
        yaw += sixth_h * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3])
        v += sixth_h * (k1[4] + 2.0 * k2[4] + 2.0 * k3[4] + k4[4])
        steer += sixth_h * (k1[5] + 2.0 * k2[5] + 2.0 * k3[5] + k4[5])
        v_lag += sixth_h * (k1[6] + 2.0 * k2[6] + 2.0 * k3[6] + k4[6])

    out = np.empty(NX, dtype=float)
    out[IX], out[IY], out[2] = px, py, pz
    out[IROLL] = (roll + math.pi) % (2.0 * math.pi) - math.pi
    out[IPITCH] = (pitch + math.pi) % (2.0 * math.pi) - math.pi
    out[IYAW] = (yaw + math.pi) % (2.0 * math.pi) - math.pi
    out[IV], out[ISTEER], out[IV_LAG] = v, steer, v_lag
    return out


def _vec_deadzone(u: np.ndarray, deadzone: float) -> tuple[np.ndarray, np.ndarray]:
    if deadzone <= 0.0:
        return u, np.ones_like(u)
    d = min(deadzone, 0.9)
    inv_norm = 1.0 / (1.0 - d * math.tanh(1.0 / d))
    th = np.tanh(u / d)
    return (u - d * th) * inv_norm, (th * th) * inv_norm


def _vec_sat_slope(raw: np.ndarray, limit: float) -> np.ndarray:
    if limit <= 0.0:
        return np.ones_like(raw)
    th = np.tanh(raw / limit)
    return 1.0 - th * th


def _vec_steer_gain(
    p: RoverParams, v: np.ndarray, u0_eff: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    g_fl, g_fr = p.steer_gain_fwd_left, p.steer_gain_fwd_right
    g_rl, g_rr = p.steer_gain_rev_left, p.steer_gain_rev_right
    if g_fl == g_fr == g_rl == g_rr:
        d_max = np.full_like(v, p.max_steer_rad * g_fl)
        return d_max, np.zeros_like(v), d_max
    th_v = np.tanh(v / STEER_BLEND_SPEED_MPS)
    th_u = np.tanh(u0_eff / STEER_BLEND_STICK)
    av = 0.5 * (1.0 + th_v)
    au = 0.5 * (1.0 + th_u)
    dav_dv = 0.5 * (1.0 - th_v * th_v) / STEER_BLEND_SPEED_MPS
    dau_du = 0.5 * (1.0 - th_u * th_u) / STEER_BLEND_STICK
    g_fwd = g_fr + au * (g_fl - g_fr)
    g_rev = g_rr + au * (g_rl - g_rr)
    g_steer = g_rev + av * (g_fwd - g_rev)
    dg_dv = dav_dv * (g_fwd - g_rev)
    dg_du = dau_du * (av * (g_fl - g_fr) + (1.0 - av) * (g_rl - g_rr))
    return (
        p.max_steer_rad * g_steer,
        p.max_steer_rad * dg_dv,
        p.max_steer_rad * (g_steer + dg_du * u0_eff),
    )


def _augmented_expm(
    rover: Rover, states: np.ndarray, controls: np.ndarray, dt: float
) -> np.ndarray:
    """Batched augmented matrix exponential ``expm(dt * [A, B; 0, 0])`` with dynamic squaring."""
    p = rover.params
    n = len(controls)
    pitch, yaw, v = states[:, IPITCH], states[:, IYAW], states[:, IV]
    steer_raw, v_lag = states[:, ISTEER], states[:, IV_LAG]
    steer = np.clip(steer_raw, -MAX_TAN_STEER_RAD, MAX_TAN_STEER_RAD)
    u0 = np.clip(controls[:, 0], -1.0, 1.0)
    u1 = np.clip(controls[:, 1], -1.0 if p.reverse else 0.0, 1.0)

    cp, sp, cy, sy, cs = np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw), np.cos(steer)
    u0_eff, d_dz = _vec_deadzone(u0, p.steer_deadzone)
    u_v_eff = v_lag if p.speed_delay_s > 0.0 else u1
    s_a = _vec_sat_slope(
        (p.top_speed_mps * u_v_eff - v) / p.speed_time_constant_s, p.max_accel_mps2
    )
    d_max, dd_dv, dd_du_term = _vec_steer_gain(p, v, u0_eff)
    s_d = _vec_sat_slope(
        (d_max * u0_eff - steer_raw) / p.steer_time_constant_s, p.steer_rate_max_rad_s
    )

    aug = np.zeros((n, NX + NU, NX + NU), dtype=float)
    aug[:, IX, IPITCH] = -v * sp * cy
    aug[:, IX, IYAW] = -v * cp * sy
    aug[:, IX, IV] = cp * cy
    aug[:, IY, IPITCH] = -v * sp * sy
    aug[:, IY, IYAW] = v * cp * cy
    aug[:, IY, IV] = cp * sy
    aug[:, 2, IPITCH] = v * cp
    aug[:, 2, IV] = sp
    aug[:, IYAW, IV] = np.tan(steer) / p.wheelbase_m
    aug[:, IYAW, ISTEER] = v / (p.wheelbase_m * cs * cs)
    aug[:, IV, IPITCH] = -9.80665 * cp
    aug[:, IV, IV] = -s_a / p.speed_time_constant_s
    aug[:, ISTEER, IV] = (s_d * dd_dv * u0_eff) / p.steer_time_constant_s
    aug[:, ISTEER, ISTEER] = -s_d / p.steer_time_constant_s
    aug[:, ISTEER, NX] = (s_d * dd_du_term / p.steer_time_constant_s) * d_dz
    if p.speed_delay_s > 0.0:
        aug[:, IV, IV_LAG] = s_a * p.top_speed_mps / p.speed_time_constant_s
        aug[:, IV_LAG, IV_LAG] = -1.0 / p.speed_delay_s
        aug[:, IV_LAG, NX + 1] = 1.0 / p.speed_delay_s
    else:
        aug[:, IV, NX + 1] = s_a * p.top_speed_mps / p.speed_time_constant_s

    min_tau = min(p.steer_time_constant_s, p.speed_time_constant_s)
    if p.speed_delay_s > 0.0:
        min_tau = min(min_tau, p.speed_delay_s)
    n_sq = max(2, math.ceil(math.log2(max(1.0, dt / max(0.25 * min_tau, 1e-3)))))
    h = dt / float(1 << n_sq)
    ha = aug * h
    ha2 = ha @ ha
    eye = np.eye(NX + NU, dtype=float)
    em = eye + ha + 0.5 * ha2 + (1.0 / 6.0) * (ha2 @ ha)
    for _ in range(n_sq):
        em = em @ em
    return em


def _batch_linearize(
    rover: Rover, xs: np.ndarray, us: np.ndarray, dt: float
) -> tuple[np.ndarray, np.ndarray]:
    """Vectorized discrete Jacobians ``(F, G)`` for all steps, midpoint-chained for coarse ``dt``."""
    n = len(xs) - 1
    if dt <= 0.1:
        em = _augmented_expm(rover, xs[:n], us, dt)
        return em[:, :NX, :NX], em[:, :NX, NX:]

    n_lin = max(2, math.ceil(dt / 0.05))
    h_lin = dt / n_lin
    mid_xs = np.zeros((n, n_lin, NX), dtype=float)
    for k in range(n):
        cur = xs[k]
        uk = us[k]
        for s in range(n_lin):
            mid_xs[k, s] = _rk4_step(rover, cur, uk, 0.5 * h_lin)
            cur = _rk4_step(rover, cur, uk, h_lin)
    flat_xs = mid_xs.reshape(n * n_lin, NX)
    flat_us = np.repeat(us, n_lin, axis=0)
    em_sub = _augmented_expm(rover, flat_xs, flat_us, h_lin).reshape(n, n_lin, NX + NU, NX + NU)
    em = em_sub[:, 0]
    for s in range(1, n_lin):
        em = em_sub[:, s] @ em
    return em[:, :NX, :NX], em[:, :NX, NX:]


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
    *,
    reaches_goal: bool = True,
) -> tuple[StageCostFn, TerminalCostFn]:
    """Bring-up (uncalibrated) quadratic stage and terminal costs for waypoints."""
    cfg = config or IlqrConfig()
    r_diag = np.array([cfg.r_steer, cfg.r_throttle], dtype=float)
    luu_const = np.diag(r_diag)
    lux_const = np.zeros((NU, NX), dtype=float)
    q_pos, q_wp, q_v = cfg.q_pos, cfg.q_wp, cfg.q_v
    qt_pos, qt_v = cfg.q_term_pos, cfg.q_term_v
    term_speed_target = 0.0 if reaches_goal else float(ref_v[-1])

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
        if reaches_goal:
            lx[IV] = qt_v * v
            v_cost = 0.5 * qt_v * v * v
        else:
            dv = abs(v) - term_speed_target
            lx[IV] = qt_v * dv * (1.0 if v >= 0.0 else -1.0)
            v_cost = 0.5 * qt_v * dv * dv
        return 0.5 * qt_pos * (dx * dx + dy * dy) + v_cost, lx, lxx

    return stage, terminal


def _waypoint_reference(
    x0: np.ndarray,
    xs: Sequence[float],
    ys: Sequence[float],
    vs: Sequence[float],
    dt: float,
    top_speed_mps: float,
    *,
    max_steps: int | None = None,
) -> tuple[np.ndarray, np.ndarray, dict[int, tuple[float, float]], bool]:
    wps = validate_waypoints(xs, ys, vs)
    ref_xy = [(float(x0[IX]), float(x0[IY]))]
    ref_v = [min(wps[0][2], top_speed_mps)]
    wp_steps: dict[int, tuple[float, float]] = {}
    px, py = ref_xy[0]
    reaches_goal = True
    cap = None if max_steps is None else max(2, int(max_steps))

    for idx, (xi, yi, vi) in enumerate(wps):
        spd = min(vi, top_speed_mps)
        steps = max(2, math.ceil((1.35 * math.hypot(xi - px, yi - py) / max(spd, 0.1)) / dt))
        for j in range(1, steps + 1):
            if cap is not None and len(ref_xy) - 1 >= cap:
                reaches_goal = False
                break
            frac = j / steps
            ref_xy.append((px + frac * (xi - px), py + frac * (yi - py)))
            ref_v.append(spd)
        else:
            wp_steps[len(ref_xy) - 1] = (xi, yi)
            px, py = xi, yi
            if cap is not None and len(ref_xy) - 1 >= cap and idx + 1 < len(wps):
                reaches_goal = False
                break
            continue
        break

    return np.asarray(ref_xy, dtype=float), np.asarray(ref_v, dtype=float), wp_steps, reaches_goal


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
        max_steps: int | None = None,
    ) -> TrajectoryPlan:
        """Plan a rover-feasible trajectory through ENU waypoints ``(x, y, v)``."""
        step_dt = self.dt if dt is None else float(dt)
        ref_xy, ref_v, wp_steps, reaches_goal = _waypoint_reference(
            x0, x, y, v, step_dt, self._rover.params.top_speed_mps, max_steps=max_steps
        )
        n_warm_wps = min(len(x), len(wp_steps) + 1)
        ctrl = KTurnController(
            x[:n_warm_wps],
            y[:n_warm_wps],
            [float(vi) / 1.35 for vi in v[:n_warm_wps]],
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
        stage, terminal = _waypoint_costs(
            ref_xy, ref_v, wp_steps, self._config, reaches_goal=reaches_goal
        )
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
            reaches_goal=reaches_goal,
        )
