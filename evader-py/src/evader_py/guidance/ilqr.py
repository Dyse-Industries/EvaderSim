"""Lean iLQR trajectory optimizer for ``evader_py.vehicles.rover.Rover``."""

from __future__ import annotations

import math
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

    # Tracker horizon and replan thresholds
    arrival_radius_m: float = 0.75
    search_window: int = 25
    horizon_steps: int = 20
    replan_stride: int = 5
    local_max_iterations: int = 8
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


def _direction_segments(states: np.ndarray) -> list[tuple[int, int, float]]:
    """Split ``plan.states`` into contiguous forward (+1) / reverse (-1) segments."""
    n = len(states)
    if n < 2:
        return [(0, max(0, n - 1), 1.0)]
    vels = states[:, IV]
    signs = np.where(vels < -0.05, -1.0, np.where(vels > 0.05, 1.0, 0.0))
    # Propagate non-zero direction across v≈0 transition samples.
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


class PlanTracker:
    """Receding-horizon iLQR tracker: nominal feedforward + ``K[k]`` perturbation feedback."""

    def __init__(  # noqa: PLR0913
        self,
        plan: TrajectoryPlan,
        *,
        config: IlqrConfig | None = None,
        arrival_radius_m: float | None = None,
        search_window: int | None = None,
        horizon_steps: int | None = None,
        replan_stride: int | None = None,
        global_replan_pos_m: float | None = None,
        global_replan_yaw_rad: float | None = None,
        global_replan_cooldown_steps: int | None = None,
    ) -> None:
        """Track ``plan`` with local iLQR, global replanning on large error, and ``K[k]``."""
        cfg = config or IlqrConfig()
        self.plan = plan
        self._config = cfg
        self._rover = Rover(plan.params)
        self._planner = RoverPlanner(
            plan.params, dt=plan.dt, max_iterations=cfg.local_max_iterations, config=cfg
        )
        self._global_planner = RoverPlanner(
            plan.params, dt=plan.dt, max_iterations=cfg.global_max_iterations, config=cfg
        )
        self._arrival_radius_m = float(
            cfg.arrival_radius_m if arrival_radius_m is None else arrival_radius_m
        )
        self._search_window = int(cfg.search_window if search_window is None else search_window)
        self._horizon_steps = int(cfg.horizon_steps if horizon_steps is None else horizon_steps)
        self._replan_stride = int(cfg.replan_stride if replan_stride is None else replan_stride)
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
        self._steps_since_global = float(self._global_replan_cooldown)
        self.global_replans = 0
        self._segments = _direction_segments(plan.states)
        self._seg = 0
        self._idx = 0
        self._cursor = 0.0
        self._next_wp = 0
        self._local: TrajectoryPlan | None = None
        self._local_cursor = 0.0
        self._last_u = np.zeros(NU, dtype=float)
        self._est_steer = float(plan.states[0, ISTEER])
        self._est_v_lag = float(plan.states[0, IV_LAG])

    def update_config(self, config: IlqrConfig) -> None:
        """Apply updated tracker/planner parameters atomically."""
        self._config = config
        self._planner = RoverPlanner(
            self.plan.params,
            dt=self.plan.dt,
            max_iterations=config.local_max_iterations,
            config=config,
        )
        self._global_planner = RoverPlanner(
            self.plan.params,
            dt=self.plan.dt,
            max_iterations=config.global_max_iterations,
            config=config,
        )
        self._arrival_radius_m = float(config.arrival_radius_m)
        self._search_window = int(config.search_window)
        self._horizon_steps = int(config.horizon_steps)
        self._replan_stride = int(config.replan_stride)
        self._local_replan_pos_m = float(config.local_replan_pos_m)
        self._local_replan_yaw_rad = float(config.local_replan_yaw_rad)
        self._global_replan_pos_m = float(config.global_replan_pos_m)
        self._global_replan_yaw_rad = float(config.global_replan_yaw_rad)
        self._global_replan_cooldown = int(config.global_replan_cooldown_steps)
        self._local = None

    @property
    def index(self) -> int:
        """Current tracked index along ``plan.states``."""
        return self._idx

    def _to_command(self, k: int, u: np.ndarray, state: np.ndarray) -> PlanStepCommand:
        """Convert rover stick command ``u`` at ``state`` to body-frame ``(vx, yaw_rate)``."""
        p = self.plan.params
        vx = float(p.top_speed_mps * u[1])
        s_dot = float(self._rover.dynamics(state, u)[ISTEER])
        steer_mid = max(
            -MAX_TAN_STEER_RAD,
            min(MAX_TAN_STEER_RAD, float(state[ISTEER]) + 0.5 * s_dot * self.plan.dt),
        )
        yaw_rate = float(state[IV]) * math.tan(steer_mid) / p.wheelbase_m
        return PlanStepCommand(
            index=k,
            course_rad=float(self.plan.states[k, IYAW]),
            vx_mps=vx,
            yaw_rate_rad_s=yaw_rate,
            steer=float(u[0]),
            throttle=float(u[1]),
        )

    def _replan_local(self, k: int, x_curr: np.ndarray) -> None:
        """Solve a short-horizon iLQR recovery plan from ``x_curr`` onto ``plan.states[k:]``."""
        n = len(self.plan.controls)
        h = min(self._horizon_steps, n - k)
        ref_states = self.plan.states[k : k + h + 1]
        ref_controls = self.plan.controls[k : k + h]
        stage, terminal = _tracking_costs(ref_states, ref_controls, self._config)
        self._local = self._planner.solve(x_curr, ref_controls, stage, terminal, dt=self.plan.dt)
        self._local_cursor = 0.0

    def _replan_global(self, x_curr: np.ndarray) -> bool:
        """Re-solve the global trajectory from ``x_curr`` through remaining waypoints."""
        remaining = list(self.plan.waypoints[self._next_wp :])
        if not remaining:
            return False
        xs = [wp[1] for wp in remaining]
        ys = [wp[2] for wp in remaining]
        vs = [wp[3] for wp in remaining]
        self.plan = self._global_planner.plan_waypoints(x_curr, xs, ys, vs, dt=self.plan.dt)
        self._segments = _direction_segments(self.plan.states)
        self._seg = 0
        self._idx = 0
        self._cursor = 0.0
        self._next_wp = 0
        self._local = None
        self._local_cursor = 0.0
        self._steps_since_global = 0.0
        self.global_replans += 1
        return True

    def _advance_segment(self, px: float, py: float) -> bool:
        """Advance waypoint and segment cursors to the closest state; False when complete."""
        while self._next_wp < len(self.plan.waypoints):
            _, wx, wy, _ = self.plan.waypoints[self._next_wp]
            if math.hypot(wx - px, wy - py) <= self._arrival_radius_m:
                self._next_wp += 1
            else:
                break

        states = self.plan.states
        while self._seg < len(self._segments):
            seg_start, seg_end, _sign = self._segments[self._seg]
            self._idx = max(self._idx, seg_start)
            end = min(seg_end + 1, self._idx + self._search_window + 1)
            dists = np.hypot(states[self._idx : end, IX] - px, states[self._idx : end, IY] - py)
            self._idx += int(np.argmin(dists))
            self._cursor = float(self._idx)

            end_dist = math.hypot(float(states[seg_end, IX]) - px, float(states[seg_end, IY]) - py)
            if end_dist <= self._arrival_radius_m:
                self._seg += 1
                self._local = None
                if self._seg >= len(self._segments):
                    return False
                self._idx = self._segments[self._seg][0]
                self._cursor = float(self._idx)
                continue
            return True
        return False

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
    ) -> PlanStepCommand | None:
        """Track ``plan`` with nominal feedforward + ``plan.gains[k] @ dx`` feedback, or None when done.

        When ``lead_s > 0``, propagates the measured state forward by ``lead_s``
        under the previous command to compensate for estimator and actuation lag.
        When ``allow_replan`` is False (e.g. high estimator covariance), skips
        local and global replanning and tracks the existing plan.
        """
        step_dt = self.plan.dt if dt_s is None else max(0.0, float(dt_s))
        dt_steps = step_dt / self.plan.dt

        x_meas = np.zeros(NX, dtype=float)
        x_meas[IX], x_meas[IY], x_meas[IYAW], x_meas[IV] = x, y, yaw_rad, speed_mps
        x_meas[ISTEER], x_meas[IV_LAG] = self._est_steer, self._est_v_lag
        x_curr = (
            _rk4_step(self._rover, x_meas, self._last_u, float(lead_s)) if lead_s > 0.0 else x_meas
        )
        px, py, pyaw = float(x_curr[IX]), float(x_curr[IY]), float(x_curr[IYAW])

        if not self._advance_segment(px, py):
            return None

        states = self.plan.states
        _seg_start, seg_end, seg_sign = self._segments[self._seg]
        k = min(self._idx, len(self.plan.controls) - 1)
        k_ref = min(k + 1, seg_end, len(self.plan.controls) - 1)

        # Outside the local stability region: trigger a full global replan when covariance allows.
        self._steps_since_global += dt_steps
        g_pos_err = math.hypot(px - float(states[k, IX]), py - float(states[k, IY]))
        g_yaw_err = abs(float(wrap_pi(pyaw - float(states[k, IYAW]))))
        if (
            allow_replan
            and self._steps_since_global >= self._global_replan_cooldown
            and (g_pos_err > self._global_replan_pos_m or g_yaw_err > self._global_replan_yaw_rad)
            and self._replan_global(x_curr)
        ):
            k = 0
            _seg_start, seg_end, seg_sign = self._segments[self._seg]
            k_ref = min(1, seg_end, len(self.plan.controls) - 1)
            states = self.plan.states
            x_curr = states[0].copy()
            g_pos_err = 0.0
            g_yaw_err = 0.0

        dx = x_curr - states[k_ref]
        dx[IYAW] = float(wrap_pi(dx[IYAW]))
        if not allow_replan or (
            g_pos_err <= self._local_replan_pos_m and g_yaw_err <= self._local_replan_yaw_rad
        ):
            self._local = None
            ref_u = self.plan.controls[k_ref]
            u = self._rover.clip_input(ref_u + self.plan.gains[k_ref] @ dx)
        else:
            local_idx = int(self._local_cursor)
            need_replan = self._local is None or local_idx >= min(
                self._replan_stride, len(self._local.controls)
            )
            if not need_replan and self._local is not None:
                ref = self._interp_local_state(self._local_cursor)
                pos_err = math.hypot(px - float(ref[IX]), py - float(ref[IY]))
                yaw_err = abs(float(wrap_pi(pyaw - float(ref[IYAW]))))
                need_replan = (
                    pos_err > self._local_replan_pos_m or yaw_err > self._local_replan_yaw_rad
                )
            if need_replan:
                self._replan_local(k_ref, x_curr)
            assert self._local is not None
            m = len(self._local.controls)
            cursor = min(self._local_cursor, float(m - 1))
            j = int(cursor)
            frac = cursor - j
            ref_x = self._interp_local_state(cursor)
            ref_u = (1.0 - frac) * self._local.controls[j] + frac * self._local.controls[
                min(j + 1, m - 1)
            ]
            ldx = x_curr - ref_x
            ldx[IYAW] = float(wrap_pi(ldx[IYAW]))
            u = self._rover.clip_input(ref_u + self._local.gains[j] @ ldx)
            self._local_cursor += dt_steps

        # Keep feedback from flipping drive direction mid-segment unless the plan itself does.
        if (seg_sign > 0.0 and ref_u[1] >= 0.0 and u[1] < 0.0) or (
            seg_sign < 0.0 and ref_u[1] <= 0.0 and u[1] > 0.0
        ):
            u[1] = 0.0

        self._last_u = u.copy()
        if step_dt > 0.0:
            x_adv = _rk4_step(self._rover, x_meas, u, step_dt)
            self._est_steer = float(x_adv[ISTEER])
            self._est_v_lag = float(x_adv[IV_LAG])
        return self._to_command(k, u, x_curr)

    def _interp_local_state(self, cursor: float) -> np.ndarray:
        """Interpolate ``self._local.states`` at fractional step ``cursor``."""
        assert self._local is not None
        st = self._local.states
        last = len(st) - 1
        c = max(0.0, min(float(cursor), float(last)))
        j = int(c)
        if j >= last:
            return st[last]
        frac = c - j
        out = (1.0 - frac) * st[j] + frac * st[j + 1]
        out[IYAW] = float(
            wrap_pi(float(st[j, IYAW]) + frac * float(wrap_pi(st[j + 1, IYAW] - st[j, IYAW])))
        )
        return out

    def step_open_loop(self, dt_s: float) -> PlanStepCommand | None:
        """Advance along the nominal feedforward (``dx = 0``) when visual lock is lost."""
        self._local = None
        n = len(self.plan.controls)
        self._cursor += max(0.0, float(dt_s)) / self.plan.dt
        k = int(self._cursor)
        if k >= n:
            self._idx = n
            return None
        self._idx = k
        while self._seg + 1 < len(self._segments) and k > self._segments[self._seg][1]:
            self._seg += 1
        u = self.plan.controls[k]
        s = self.plan.states[k]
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


def _batch_linearize(
    rover: Rover, xs: np.ndarray, us: np.ndarray, dt: float
) -> tuple[np.ndarray, np.ndarray]:
    """Vectorized discrete Jacobians ``(F, G)`` for all steps via scaling-and-squaring."""
    p = rover.params
    n = len(xs) - 1
    pitch, yaw, v = xs[:n, IPITCH], xs[:n, IYAW], xs[:n, IV]
    steer_raw, v_lag = xs[:n, ISTEER], xs[:n, IV_LAG]
    steer = np.clip(steer_raw, -MAX_TAN_STEER_RAD, MAX_TAN_STEER_RAD)
    u0 = np.clip(us[:, 0], -1.0, 1.0)
    u1 = np.clip(us[:, 1], -1.0 if p.reverse else 0.0, 1.0)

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

    # Scaling and squaring: expm(dt * aug) = (I + h*A + h^2*A^2/2 + h^3*A^3/6)^4
    h = 0.25 * dt
    hA = aug * h
    hA2 = hA @ hA
    eye = np.eye(NX + NU, dtype=float)
    em = eye + hA + 0.5 * hA2 + (1.0 / 6.0) * (hA2 @ hA)
    em = em @ em
    em = em @ em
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
        lx[IX], lx[IY], lx[IV] = qt_pos * dx, qt_pos * dy, qt_v * v
        lxx[IX, IX] = lxx[IY, IY] = qt_pos
        lxx[IV, IV] = qt_v
        return 0.5 * qt_pos * (dx * dx + dy * dy) + 0.5 * qt_v * v * v, lx, lxx

    return stage, terminal


def _waypoint_reference(
    x0: np.ndarray,
    xs: Sequence[float],
    ys: Sequence[float],
    vs: Sequence[float],
    dt: float,
    top_speed_mps: float,
) -> tuple[np.ndarray, np.ndarray, dict[int, tuple[float, float]]]:
    if not (len(xs) == len(ys) == len(vs)) or len(xs) < 1:
        raise ValueError("waypoints x, y, v must be non-empty and equal length")
    ref_xy = [(float(x0[IX]), float(x0[IY]))]
    ref_v = [min(float(vs[0]), top_speed_mps)]
    wp_steps: dict[int, tuple[float, float]] = {}
    px, py = ref_xy[0]
    for xi, yi, vi in zip(xs, ys, vs, strict=True):
        if not (math.isfinite(xi) and math.isfinite(yi) and math.isfinite(vi)) or vi <= 0.0:
            raise ValueError("waypoints must be finite and speeds must be positive")
        spd = min(float(vi), top_speed_mps)
        steps = max(2, math.ceil((1.35 * math.hypot(xi - px, yi - py) / max(spd, 0.1)) / dt))
        for j in range(1, steps + 1):
            frac = j / steps
            ref_xy.append((px + frac * (xi - px), py + frac * (yi - py)))
            ref_v.append(spd)
        wp_steps[len(ref_xy) - 1] = (float(xi), float(yi))
        px, py = float(xi), float(yi)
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
        # Warm-start with KTurnController rollout to avoid the v=0 steer singularity.
        ctrl = KTurnController(x, y, v, self._rover.params)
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
