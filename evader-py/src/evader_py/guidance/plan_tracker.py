"""Tracks a trajectory plan and requests replans."""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Sequence
from dataclasses import dataclass, replace

import numpy as np

from evader_py.guidance.global_planner import plan_global
from evader_py.guidance.ilqr import _stage_cost_breakdown
from evader_py.guidance.plan import (
    IlqrConfig,
    TrajectoryPlan,
    _plan_segments,
    _project_cursor,
    _sample_plan_gain,
    _sample_plan_state,
    resolve_cruise_speed,
    validate_waypoints,
)
from evader_py.guidance.solve_worker import (
    _AsyncSolveWorker,
    _execute_solve,
    _SolveRequest,
    _SolveResult,
)
from evader_py.vehicles.rover import (
    ISTEER,
    IV,
    IV_LAG,
    IX,
    IY,
    IYAW,
    MAX_TAN_STEER_RAD,
    NU,
    NX,
    Rover,
    RoverParams,
    wrap_pi,
)
from evader_py.vehicles.rover_dynamics import _rk4_step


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


class PlanTracker:
    """20 Hz TVLQR controller tracking a fine local plan along a curvature-bounded global plan."""

    def __init__(  # noqa: PLR0913
        self,
        plan: TrajectoryPlan,
        *,
        config: IlqrConfig | None = None,
        waypoints: Sequence[tuple[float, float]] | None = None,
        speed_mps: float | None = None,
        async_solve: bool = False,
        arrival_radius_m: float | None = None,
        search_window: int | None = None,
        horizon_steps: int | None = None,
        replan_stride: int | None = None,
        global_replan_pos_m: float | None = None,
        global_replan_cooldown_steps: int | None = None,
    ) -> None:
        """Initialize the 20 Hz controller from an initial global ``plan`` and optional worker."""
        cfg = config or IlqrConfig()
        self.plan = plan
        self._config = cfg
        self._rover = Rover(plan.params)
        self._speed_mps = (
            None if speed_mps is None else resolve_cruise_speed(speed_mps, plan.params)
        )
        self._async_solve = bool(async_solve)
        self._worker: _AsyncSolveWorker | None = _AsyncSolveWorker() if self._async_solve else None
        if waypoints is not None:
            self._mission_waypoints = tuple((float(w[0]), float(w[1])) for w in waypoints)
        else:
            self._mission_waypoints = tuple((float(w[1]), float(w[2])) for w in plan.waypoints)
        self._apply_thresholds(
            cfg,
            arrival_radius_m=arrival_radius_m,
            search_window=search_window,
            horizon_steps=horizon_steps,
            replan_stride=replan_stride,
            global_replan_pos_m=global_replan_pos_m,
            global_replan_cooldown_steps=global_replan_cooldown_steps,
        )
        self._steps_since_global = float(self._global_replan_cooldown)
        self.global_replans = 0
        self._segments = _plan_segments(plan)
        self._seg = 0
        self._idx = self._segments[0][0]
        self._cursor = float(self._idx)
        self._plan_wp_offset = 0
        self._next_wp = 0
        self._progress = (-1, math.inf)
        self._no_progress_s = 0.0
        self._index_still_s = 0.0
        self._gen = 0
        self._clock_s = 0.0
        self._local: TrajectoryPlan | None = None
        self._local_cursor = 0.0
        self._last_u = np.zeros(NU, dtype=float)
        self._x_est = plan.states[0].copy()
        # Ring buffer of (t_start, t_end, u_cmd, steer_at_t_start, v_lag_at_t_start)
        self._cmd_history: deque[tuple[float, float, np.ndarray, float, float]] = deque(maxlen=64)
        self.last_debug: PlanStepDebug | None = None

    @classmethod
    def from_waypoints(
        cls,
        x0: np.ndarray,
        xs: Sequence[float],
        ys: Sequence[float],
        params: RoverParams | None = None,
        *,
        speed_mps: float | None = None,
        config: IlqrConfig | None = None,
        async_solve: bool = False,
    ) -> PlanTracker:
        """Seed the curvature-bounded global plan + initial local plan and return a ``PlanTracker``."""
        cfg = config or IlqrConfig()
        p = params or RoverParams()
        raw_wps = validate_waypoints(xs, ys)
        cruise_mps = resolve_cruise_speed(speed_mps, p)
        g_plan = plan_global(x0, raw_wps, p, cfg, speed_mps=cruise_mps)
        active_wps = tuple((float(w[1]), float(w[2])) for w in g_plan.waypoints) or raw_wps
        tracker = cls(
            g_plan,
            config=cfg,
            waypoints=active_wps,
            speed_mps=cruise_mps,
            async_solve=async_solve,
        )
        tracker._x_est = np.asarray(x0, dtype=float).copy()
        seg_start, seg_end, seg_sign = tracker._segments[0]
        res = _execute_solve(
            _SolveRequest(
                gen=0,
                req_time_s=0.0,
                x_req=np.asarray(x0, dtype=float).copy(),
                need_global=False,
                global_reason="",
                local_reason="init",
                next_wp=0,
                mission_waypoints=active_wps,
                speed_mps=cruise_mps,
                global_plan=g_plan,
                seg_start=seg_start,
                seg_end=seg_end,
                seg_sign=seg_sign,
                g_cursor=float(seg_start),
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
        global_replan_cooldown_steps: int | None = None,
    ) -> None:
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
            wx, wy = self._mission_waypoints[self._next_wp]
            if math.hypot(wx - px, wy - py) <= self._arrival_radius_m:
                if self._next_wp == n_wps - 1 and not self._near_final_end():
                    break
                self._next_wp += 1
            else:
                break
        if g_pos_err <= self._global_replan_pos_m:
            for local_i, (wp_step, _wx, _wy) in enumerate(self.plan.waypoints):
                mission_i = self._plan_wp_offset + local_i
                if mission_i < n_wps - 1 and mission_i >= self._next_wp and self._idx > wp_step:
                    self._next_wp = mission_i + 1

    def stalled(self, x: float, y: float, dt_s: float) -> bool:
        """True after ``progress_timeout_s`` without getting one spacing closer to next waypoint."""
        if not self._mission_waypoints:
            return False
        wp = min(self._next_wp, len(self._mission_waypoints) - 1)
        left_m = math.hypot(self._mission_waypoints[wp][0] - x, self._mission_waypoints[wp][1] - y)
        best_wp, best_m = self._progress
        if wp != best_wp or left_m <= best_m - self._config.global_spacing_m:
            self._progress = (wp, left_m)
            self._no_progress_s = 0.0
        else:
            self._no_progress_s += dt_s
        return self._no_progress_s >= self._config.progress_timeout_s

    def _near_final_end(self) -> bool:
        if self._seg + 1 < len(self._segments):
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
        if self._seg + 1 < len(self._segments):
            seg_chord = math.hypot(
                float(states[seg_end, IX] - states[seg_start, IX]),
                float(states[seg_end, IY] - states[seg_start, IY]),
            )
            cusp_radius = min(0.40, self._arrival_radius_m, max(0.18, 0.35 * seg_chord))
            near_cusp = (seg_end - self._cursor) <= max(2.5, 0.25 * (seg_end - seg_start))
            if near_cusp and end_dist <= cusp_radius:
                self._seg += 1
                self._gen += 1
                self._local = None
                self._idx = self._segments[self._seg][0]
                self._cursor = float(self._idx)
            return True

        at_final_tail = self._idx + g_search >= seg_end and end_dist <= self._arrival_radius_m
        if at_final_tail:
            if self._mission_waypoints:
                gx, gy = self._mission_waypoints[-1]
                plan_err = math.hypot(
                    gx - float(states[seg_end, IX]), gy - float(states[seg_end, IY])
                )
                if math.hypot(gx - px, gy - py) > max(self._arrival_radius_m, plan_err + 0.15):
                    return True
            return False
        return True

    def _check_global_replan(self, g_pos_err: float) -> str:
        """Return the global replan trigger (``pos_err``, ``stuck`` or ``""``)."""
        if not self._mission_waypoints or self._next_wp >= len(self._mission_waypoints):
            return ""
        if not self._global_cooldown_ready():
            return ""
        if g_pos_err > self._global_replan_pos_m:
            return "pos_err"
        if self._index_still_s >= self._global_replan_cooldown * self._config.dt:
            return "stuck"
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
            self._segments = _plan_segments(self.plan)
            self._seg = 0
            seg_start, seg_end, _ = self._segments[0]
            self._cursor = min(float(seg_end), float(seg_start) + lag_s / self.plan.dt)
            self._idx = int(self._cursor)
            self._steps_since_global = lag_s / self.plan.dt
            self._index_still_s = 0.0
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
        seg_start, seg_end, seg_sign = self._segments[self._seg]
        warm = self._warm_local_tail() if not need_global else None
        req = _SolveRequest(
            gen=self._gen,
            req_time_s=t_now,
            x_req=x_curr.copy(),
            need_global=need_global,
            global_reason=g_reason,
            local_reason=l_reason,
            next_wp=self._next_wp,
            mission_waypoints=self._mission_waypoints,
            speed_mps=self._speed_mps,
            global_plan=self.plan,
            seg_start=seg_start,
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

    def _predict_lead(self, x_meas: np.ndarray, t_now: float, lead_s: float) -> np.ndarray:
        """Propagate ``x_meas`` from ``t_now - lead_s`` to ``t_now`` across applied command history."""
        if lead_s <= 0.0:
            return x_meas.copy()
        if not self._cmd_history:
            return _rk4_step(self._rover, x_meas, self._last_u, lead_s)

        t_meas = t_now - lead_s
        state = x_meas.copy()
        # Time-align internal actuator states to t_meas using earliest overlapping history interval
        for t0, t1, u_h, st_0, vl_0 in self._cmd_history:
            if t1 > t_meas + 1e-9:
                state[ISTEER] = st_0
                state[IV_LAG] = vl_0
                if t_meas > t0 + 1e-9:
                    sub = _rk4_step(self._rover, state, u_h, t_meas - t0)
                    state[ISTEER] = sub[ISTEER]
                    state[IV_LAG] = sub[IV_LAG]
                break

        cur_t = t_meas
        for t0, t1, u_h, _st_0, _vl_0 in self._cmd_history:
            if t1 <= cur_t + 1e-9:
                continue
            if t0 > cur_t + 1e-9:
                gap = min(t0, t_now) - cur_t
                if gap > 1e-9:
                    state = _rk4_step(self._rover, state, u_h, gap)
                    cur_t += gap
            if cur_t >= t_now - 1e-9:
                break
            span = min(t1, t_now) - cur_t
            if span > 1e-9:
                state = _rk4_step(self._rover, state, u_h, span)
                cur_t += span
            if cur_t >= t_now - 1e-9:
                break

        if t_now - cur_t > 1e-9:
            state = _rk4_step(self._rover, state, self._last_u, t_now - cur_t)
        return state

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
        c_pos, c_yaw, c_v, c_u = _stage_cost_breakdown(x_curr, ref_x, u - ref_u, self._config)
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
        """Evaluate 20 Hz TVLQR feedback on the active local plan without blocking on solves."""
        step_dt = self._config.dt if dt_s is None else max(0.0, float(dt_s))
        if now_s is not None:
            self._clock_s = float(now_s)
        else:
            self._clock_s += step_dt
        t_now = self._clock_s

        g_rep, g_reason, l_rep, l_reason = False, "", False, ""
        if self._worker is not None:
            completed = self._worker.poll()
            if completed is not None:
                g_rep, g_reason, l_rep, l_reason = self._apply_solve_result(completed, t_now)

        x_meas = np.zeros(NX, dtype=float)
        x_meas[IX], x_meas[IY], x_meas[IYAW], x_meas[IV] = x, y, yaw_rad, speed_mps
        x_meas[ISTEER], x_meas[IV_LAG] = self._x_est[ISTEER], self._x_est[IV_LAG]
        x_curr = self._predict_lead(x_meas, t_now, max(0.0, float(lead_s)))
        px, py, pyaw = float(x_curr[IX]), float(x_curr[IY]), float(x_curr[IYAW])

        idx_before = self._idx
        if not self._advance_segment(px, py):
            return None
        self._index_still_s = 0.0 if self._idx != idx_before else self._index_still_s + step_dt

        seg_end = self._segments[self._seg][1]
        self._steps_since_global += step_dt / self.plan.dt
        g_ref = _sample_plan_state(self._rover, self.plan, self._cursor, seg_end=seg_end)
        g_pos_err = math.hypot(px - float(g_ref[IX]), py - float(g_ref[IY]))
        g_yaw_err = abs(float(wrap_pi(pyaw - float(g_ref[IYAW]))))
        self._advance_waypoints(px, py, g_pos_err)

        if allow_replan:
            trig_g = self._check_global_replan(g_pos_err)
            trig_l = "global" if trig_g else self._check_local_replan(px, py, pyaw)
            ig, igr, il, ilr = self._dispatch_replan(t_now, x_curr, trig_g, trig_l)
            if ig or il:
                g_rep, g_reason, l_rep, l_reason = ig, igr, il, ilr
                if g_rep:
                    seg_end = self._segments[self._seg][1]
                    g_ref = _sample_plan_state(
                        self._rover, self.plan, self._cursor, seg_end=seg_end
                    )
                    g_pos_err = math.hypot(px - float(g_ref[IX]), py - float(g_ref[IY]))
                    g_yaw_err = abs(float(wrap_pi(pyaw - float(g_ref[IYAW]))))

        return self._compute_feedback(
            t_now=t_now,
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
        t_now: float,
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
        seg_start, seg_end, seg_sign = self._segments[self._seg]
        k = min(self._idx, len(self.plan.controls) - 1)
        k_ref = min(k + 1, seg_end, len(self.plan.controls) - 1)

        if self._local is not None and self._local_cursor < float(len(self._local.controls)):
            mode = "local_ilqr"
            ref_x = _sample_plan_state(self._rover, self._local, self._local_cursor)
            ref_u, gain = _sample_plan_gain(self._local, self._local_cursor)
            self._local_cursor += step_dt / self._local.dt
        else:
            mode = "global_fb"
            c_fb = max(float(seg_start), min(float(seg_end), self._cursor))
            ref_x = _sample_plan_state(self._rover, self.plan, c_fb, seg_end=seg_end)
            ref_u, gain = _sample_plan_gain(self.plan, c_fb, seg_start=seg_start, seg_end=seg_end)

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
            self._cmd_history.append(
                (
                    t_now,
                    t_now + step_dt,
                    u.copy(),
                    float(x_curr[ISTEER]),
                    float(x_curr[IV_LAG]),
                )
            )
            while self._cmd_history and self._cmd_history[0][1] < t_now - 1.0:
                self._cmd_history.popleft()
            self._x_est = _rk4_step(self._rover, x_curr, u, step_dt)
        return self._to_command(k, u, x_curr)

    def step_open_loop(self, dt_s: float, *, now_s: float | None = None) -> PlanStepCommand | None:
        """Follow the active plan from dead-reckoned state without replanning when odom is lost."""
        s = self._x_est
        cmd = self.step(
            float(s[IX]),
            float(s[IY]),
            float(s[IYAW]),
            float(s[IV]),
            dt_s,
            lead_s=0.0,
            allow_replan=False,
            now_s=now_s,
        )
        if cmd is not None and self.last_debug is not None:
            self.last_debug = replace(self.last_debug, mode="open_loop")
        return cmd
