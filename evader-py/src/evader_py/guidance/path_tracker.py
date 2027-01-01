"""Follows a ``GlobalPlan`` with the local iLQR and replans when that is not enough."""

from __future__ import annotations

import logging
import math
from collections import deque
from collections.abc import Sequence
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass

import numpy as np

from evader_py.guidance.global_planner import GlobalPlan, GlobalPlanner
from evader_py.guidance.local_solver import IlqrSolver, LocalPlan, step_model
from evader_py.guidance.plan import _project_cursor
from evader_py.guidance.planning_model import PSTEER, PX, PY, PYAW

_LOG = logging.getLogger(__name__)
_HISTORY_S = 1.0  # commands kept for delay prediction


@dataclass(frozen=True)
class TrackStep:
    """Sticks for one tick, and what produced them."""

    steer: float
    throttle: float
    index: int  # step along the global plan
    x: np.ndarray  # predicted rover state now
    ref_x: np.ndarray
    ref_u: np.ndarray
    gain: np.ndarray
    local: bool  # tracking the iLQR plan, not the global one
    plan_error_m: float  # distance to the global plan
    new_global: bool
    new_local: bool


@dataclass(frozen=True)
class _Solved:
    t: float
    plan: GlobalPlan
    segment: int
    local: LocalPlan
    new_global: bool


class PathTracker:
    """One cursor along the plan decides the segment, the waypoints left and when to stop."""

    def __init__(
        self,
        planner: GlobalPlanner,
        solver: IlqrSolver,
        x0: np.ndarray,
        waypoints: Sequence[tuple[float, float]],
        speed_mps: float | None = None,
        *,
        background: bool = False,
    ) -> None:
        """Plan from ``x0``. With ``background``, later solves run in a worker thread."""
        self._planner, self._solver, self._speed = planner, solver, speed_mps
        self._pool = ThreadPoolExecutor(1, "evader_ilqr") if background else None
        self._job: Future[_Solved] | None = None
        self._x = np.asarray(x0, dtype=float)
        self._t: float | None = None
        self._sent: deque[tuple[float, np.ndarray, float]] = deque()  # (time, sticks, steering)
        self._progress: tuple[tuple[float, float], float, float] | None = None
        self.local_plan: LocalPlan | None = None
        self._set_plan(planner.plan(self._x, waypoints, speed_mps), -math.inf)

    def _set_plan(self, plan: GlobalPlan, now: float) -> None:
        self.plan = plan
        self._segment, self._cursor = 0, 0.0
        self._replanned_t = self._moved_t = now
        self._local_t = 0.0
        self.local_plan = None

    def close(self) -> None:
        """Stop the worker thread."""
        if self._pool is not None:
            self._pool.shutdown(wait=False, cancel_futures=True)

    def waypoints_left(self) -> list[tuple[float, float]]:
        """Waypoints the cursor has not passed."""
        return [(x, y) for k, x, y in self.plan.waypoints if k > self._cursor]

    def step(
        self,
        x: float,
        y: float,
        yaw: float,
        speed: float,
        now_s: float,
        *,
        lead_s: float = 0.0,
        allow_replan: bool = True,
    ) -> TrackStep | None:
        """Sticks for a pose measured ``lead_s`` ago, or ``None`` once the plan is finished."""
        return self._step(
            self._predict(np.array([x, y, yaw, speed, 0.0]), now_s - lead_s, now_s),
            now_s,
            allow_replan,
        )

    def step_open_loop(self, now_s: float) -> TrackStep | None:
        """Keep following from the predicted state while odometry is lost, without solving."""
        since = now_s if self._t is None else self._t
        return self._step(self._predict(self._x, since, now_s), now_s, False)

    def stalled(self, now_s: float) -> bool:
        """Whether ``progress_timeout_s`` passed without nearing the next waypoint."""
        cfg = self._solver.cfg
        wp = (self.waypoints_left() or [self.plan.waypoints[-1][1:]])[0]
        left = math.dist(wp, self._x[[PX, PY]])
        if (
            self._progress is None
            or wp != self._progress[0]
            or left <= self._progress[1] - cfg.global_spacing_m
        ):
            self._progress = (wp, left, now_s)
        return now_s - self._progress[2] >= cfg.progress_timeout_s

    def _predict(self, x: np.ndarray, since: float, now: float) -> np.ndarray:
        """Run the sticks sent after ``since``. Steering is not measured, so it is always modeled."""
        x = x.copy()
        x[PSTEER] = self._x[PSTEER]
        model = self._solver.model
        ends = [*(t for t, _, _ in list(self._sent)[1:]), now]
        t_x = None
        for (start, u, steer), end in zip(self._sent, ends, strict=False):
            if end <= since:
                continue
            if t_x is None:
                x[PSTEER] = steer
                if since > start:
                    x[PSTEER] = step_model(model, x, u, since - start)[PSTEER]
                t_x = max(since, start)
            if end > t_x:
                x = step_model(model, x, u, end - t_x)
                t_x = end
        return x

    def _advance(self, x: np.ndarray, now: float) -> bool:
        """Move the cursor to the nearest point ahead. False once the last segment is done."""
        cfg, segments = self._solver.cfg, self.plan.segments
        _, end, _ = segments[self._segment]
        k = int(self._cursor)
        window = min(end, k + cfg.search_window)
        cursor = _project_cursor(
            self.plan.states, float(x[PX]), float(x[PY]), k, window, self._cursor
        )
        if int(cursor) > k:
            self._moved_t = now
        self._cursor = cursor
        if self._segment == len(segments) - 1:
            rest = self.plan.states[int(cursor) : end + 1, [PX, PY]]
            return float(np.hypot(*np.diff(rest, axis=0).T).sum()) > cfg.arrival_radius_m
        if cursor >= end - 1:
            self._segment += 1
            self._cursor, self._moved_t, self.local_plan = float(end), now, None
        return True

    def _needs_global(self, error_m: float, now: float) -> bool:
        cfg = self._solver.cfg
        cooldown = cfg.global_replan_cooldown_steps * cfg.dt
        stuck = now - self._moved_t >= cooldown
        return now - self._replanned_t >= cooldown and (error_m > cfg.global_replan_pos_m or stuck)

    def _solve(
        self,
        x: np.ndarray,
        now: float,
        waypoints: list[tuple[float, float]] | None,
        plan: GlobalPlan,
        segment: int,
        cursor: float,
    ) -> _Solved:
        """Solve locally, after a global replan through ``waypoints`` when given.

        Runs in the worker, so it takes the tracker's position as arguments.
        """
        if waypoints:
            plan, segment, cursor = self._planner.plan(x, waypoints, self._speed), 0, 0.0
        cfg = self._solver.cfg
        at = cursor + np.arange(cfg.horizon_steps + 1)
        ref_x, ref_u = plan.sample(at, segment)
        return _Solved(now, plan, segment, self._solver.solve(x, ref_x, ref_u), bool(waypoints))

    def _collect(self, done: _Solved) -> tuple[bool, bool]:
        """Use a finished solve unless the tracker has moved on to another segment."""
        if done.new_global:
            self._set_plan(done.plan, done.t)
        elif done.plan is not self.plan or done.segment != self._segment:
            return False, False
        self.local_plan, self._local_t = done.local, done.t
        return done.new_global, True

    def _step(self, x: np.ndarray, now: float, allow_replan: bool) -> TrackStep | None:
        cfg, model = self._solver.cfg, self._solver.model
        if self._t is None:
            self._moved_t = now
        new_global = new_local = False
        if self._job is not None and self._job.done():
            job, self._job = self._job, None
            if job.exception() is None:
                new_global, new_local = self._collect(job.result())
            else:
                _LOG.error("solve failed, keeping the current plan: %s", job.exception())
        if not self._advance(x, now):
            return None

        ref_x, _ = self.plan.sample(np.array([self._cursor]), self._segment)
        error_m = math.dist(x[:2], ref_x[0, :2])
        if allow_replan and self._job is None:
            waypoints = self.waypoints_left() if self._needs_global(error_m, now) else None
            due = self.local_plan is None or now - self._local_t >= cfg.replan_stride * cfg.dt
            if waypoints or due:
                args = (x, now, waypoints, self.plan, self._segment, self._cursor)
                if self._pool is None:
                    new_global, new_local = self._collect(self._solve(*args))
                else:
                    self._job = self._pool.submit(self._solve, *args)

        ref_x, ref_u, gain, local = self._reference(now)
        err = x - ref_x
        err[PYAW] = math.remainder(err[PYAW], math.tau)
        u = np.clip(ref_u - gain @ err, model.stick_min, model.stick_max)

        self._x, self._t = x, now
        self._sent.append((now, u, float(x[PSTEER])))
        while self._sent[0][0] < now - _HISTORY_S:
            self._sent.popleft()
        return TrackStep(
            steer=float(u[0]),
            throttle=float(u[1]),
            index=int(self._cursor),
            x=x,
            ref_x=ref_x,
            ref_u=ref_u,
            gain=gain,
            local=local,
            plan_error_m=error_m,
            new_global=new_global,
            new_local=new_local,
        )

    def _reference(self, now: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, bool]:
        """State, sticks and gain to track: the local plan by time, else the global by position."""
        if self.local_plan is not None:
            at = (now - self._local_t) / self.local_plan.dt
            if at < len(self.local_plan.controls):
                k, xs = int(at), self.local_plan.states
                ref_x = xs[k] + (at - k) * (xs[k + 1] - xs[k])
                return ref_x, self.local_plan.controls[k], self.local_plan.gains[k], True
        ref_x, ref_u = self.plan.sample(np.array([self._cursor, self._cursor]), self._segment)
        k = min(int(self._cursor), self.plan.segments[self._segment][1] - 1)
        return ref_x[0], ref_u[0], self.plan.gains[k], False
