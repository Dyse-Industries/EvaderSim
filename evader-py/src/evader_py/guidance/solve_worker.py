"""Background solve requests for ``PlanTracker``."""

from __future__ import annotations

import logging
import math
import threading
from dataclasses import dataclass

import numpy as np

from evader_py.guidance.global_planner import plan_global
from evader_py.guidance.ilqr import RoverPlanner, _rollout, _total_cost, _tracking_costs
from evader_py.guidance.plan import (
    IlqrConfig,
    TrajectoryPlan,
    _plan_segments,
    _sample_plan_gain,
    _sample_plan_state,
)
from evader_py.vehicles.rover import IV, IV_LAG, IX, IY, NU, NX, Rover, RoverParams

_LOG = logging.getLogger(__name__)


def _resample_local_reference(
    rover: Rover,
    global_plan: TrajectoryPlan,
    g_cursor: float,
    seg_start: int,
    seg_end: int,
    local_dt: float,
    horizon_steps: int,
) -> tuple[np.ndarray, np.ndarray]:
    """Resample a ``horizon_steps`` local reference at ``local_dt`` within ``[seg_start, seg_end]``."""
    n_ctrl = len(global_plan.controls)
    g_end = float(min(seg_end, n_ctrl))
    h = max(1, int(horizon_steps))
    step_ratio = local_dt / global_plan.dt
    ref_states = np.zeros((h + 1, NX), dtype=float)
    ref_controls = np.zeros((h, NU), dtype=float)
    end_state = _sample_plan_state(rover, global_plan, g_end, seg_end=seg_end)
    end_state[IV] = 0.0
    end_state[IV_LAG] = 0.0

    for m in range(h + 1):
        cm = max(float(seg_start), g_cursor + m * step_ratio)
        if cm < g_end - 1e-9:
            ref_states[m] = _sample_plan_state(rover, global_plan, cm, seg_end=seg_end)
            if m < h:
                ref_controls[m] = _sample_plan_gain(
                    global_plan, cm, seg_start=seg_start, seg_end=seg_end
                )[0]
        else:
            ref_states[m] = end_state
    return ref_states, ref_controls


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
    mission_waypoints: tuple[tuple[float, float], ...]
    speed_mps: float | None
    global_plan: TrajectoryPlan
    seg_start: int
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
    """Run global (if requested) chained into local Box-DDP iLQR without touching tracker state."""
    cfg = req.config
    rover = Rover(req.params)
    g_plan = req.global_plan
    g_replanned = False
    g_cursor = req.g_cursor
    seg_start = req.seg_start
    seg_end = req.seg_end
    seg_sign = req.seg_sign

    if req.need_global and req.next_wp < len(req.mission_waypoints):
        rem = req.mission_waypoints[req.next_wp :]
        g_plan = plan_global(req.x_req, rem, req.params, cfg, speed_mps=req.speed_mps)
        g_replanned = True
        segs = _plan_segments(g_plan)
        seg_start, seg_end, seg_sign = segs[0]
        g_cursor = float(seg_start)

    ref_states, ref_controls = _resample_local_reference(
        rover, g_plan, g_cursor, seg_start, seg_end, cfg.dt, cfg.horizon_steps
    )
    stage, terminal = _tracking_costs(ref_states, ref_controls, cfg)

    u_ref_init = ref_controls.copy()
    dist_to_end = math.hypot(
        float(req.x_req[IX] - ref_states[-1, IX]),
        float(req.x_req[IY] - ref_states[-1, IY]),
    )
    if (
        dist_to_end > 0.05
        and float(np.max(np.abs(u_ref_init[:, 1]))) < 0.05
        and abs(float(req.x_req[IV])) < 0.1
    ):
        u_ref_init[:, 1] = 0.25 * seg_sign

    u_init = u_ref_init
    if not g_replanned and req.warm_controls is not None and len(req.warm_controls) > 0:
        u_warm = u_ref_init.copy()
        n_copy = min(len(u_warm), len(req.warm_controls))
        u_warm[:n_copy] = req.warm_controls[:n_copy]
        cost_ref = _total_cost(*_rollout(rover, req.x_req, u_ref_init, cfg.dt), stage, terminal)
        cost_warm = _total_cost(*_rollout(rover, req.x_req, u_warm, cfg.dt), stage, terminal)
        if math.isfinite(cost_warm) and cost_warm <= cost_ref:
            u_init = u_warm

    l_planner = RoverPlanner(
        req.params, dt=cfg.dt, max_iterations=cfg.local_max_iterations, config=cfg
    )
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
        failing = False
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
            res: _SolveResult | None = None
            try:
                res = _execute_solve(req)
                failing = False
            except Exception:
                # Keep the thread alive so the tracker can request another solve.
                if not failing:
                    _LOG.exception("iLQR solve failed; keeping the current plan")
                failing = True
            with self._lock:
                self._busy = False
                self._inflight_global = False
                if res is not None and not self._closed:
                    self._completed = res
