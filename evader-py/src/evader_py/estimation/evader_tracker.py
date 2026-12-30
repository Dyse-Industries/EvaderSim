"""Tracker wrapper around ``EvaderEstimator``.

Manages the rewind/re-predict history buffer, ``CorrectionFade``, NIS-rejection reset,
and ``ACQUIRING / LOCKED / COASTING / LOST`` state machine without knowing vehicle,
sensor, or terrain details.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from enum import IntEnum

import numpy as np

from evader_py.estimation.evader_estimator import (
    ANGLE_IDX,
    EvaderEstimator,
    MeasurementModel,
)


class CorrectionFade:
    """Fades each pose correction into the output with time constant ``fade_s``."""

    def __init__(self, fade_s: float) -> None:
        """Initialize the correction fade with time constant ``fade_s`` (s).

        A value of ``0.0`` disables fading.

        Raises:
            ValueError: If ``fade_s`` is negative or non-finite.
        """
        if not math.isfinite(fade_s) or fade_s < 0.0:
            raise ValueError("fade_s must be finite and non-negative")
        self.fade_s = float(fade_s)
        self.offset = np.zeros(6, dtype=float)
        self._t_s: float | None = None

    def clear(self) -> None:
        """Reset the accumulated pose offset to zero (does not reset the internal timestamp)."""
        self.offset = np.zeros(6, dtype=float)

    def add(self, before: np.ndarray, after: np.ndarray) -> None:
        """Accumulate the wrapped pose correction ``before[:6] - after[:6]`` when fading is enabled."""
        if self.fade_s > 0.0:
            self.offset = self.offset + before[:6] - after[:6]
            for idx in ANGLE_IDX:
                self.offset[idx] = math.remainder(float(self.offset[idx]), math.tau)

    def output(self, x: np.ndarray, P: np.ndarray, t_s: float) -> tuple[np.ndarray, np.ndarray]:
        """Apply the decayed fade offset to state ``x`` and covariance ``P`` at time ``t_s`` (s).

        Returns ``(x, P)`` directly without copying when ``fade_s <= 0.0``. Negative time
        steps are clamped to ``0.0``. Adds ``outer(offset, offset)`` to ``P[:6, :6]``.
        """
        if self.fade_s <= 0.0:
            return x, P
        dt = 0.0 if self._t_s is None else max(0.0, t_s - self._t_s)
        self._t_s = t_s
        self.offset = self.offset * math.exp(-dt / self.fade_s)
        x, P = x.copy(), P.copy()
        x[:6] += self.offset
        for idx in ANGLE_IDX:
            x[idx] = math.remainder(float(x[idx]), math.tau)
        P[:6, :6] += np.outer(self.offset, self.offset)
        return x, P


class TrackState(IntEnum):
    """Tracking status matching ``evader_interfaces/msg/TrackStatus`` constants."""

    ACQUIRING = 0
    LOCKED = 1
    COASTING = 2
    LOST = 3


@dataclass(frozen=True)
class TrackerConfig:
    """Timing and reset thresholds for ``EvaderTracker``."""

    history_s: float = 1.0
    locked_hold_s: float = 1.5
    lost_after_s: float = 0.5
    correction_fade_s: float = 0.0
    rejects_to_reset: int = 2
    max_substep_s: float = 0.05


@dataclass(frozen=True)
class UpdateResult:
    """Outcome of processing a single measurement at ``t_ns``."""

    applied: bool
    accepted: bool
    reset: bool
    nis: float
    innovation: np.ndarray | None
    dropped_too_old: bool = False


class EvaderTracker:
    """Wraps ``EvaderEstimator`` with rewind history, fading, and track state management."""

    def __init__(self, estimator: EvaderEstimator, config: TrackerConfig | None = None) -> None:
        """Initialize the tracker with an estimator and optional timing configuration."""
        self.estimator = estimator
        self.config = config or TrackerConfig()
        self.history_ns = int(self.config.history_s * 1e9)
        self.locked_hold_ns = int(self.config.locked_hold_s * 1e9)
        self.lost_after_ns = int(self.config.lost_after_s * 1e9)
        self.fade = CorrectionFade(self.config.correction_fade_s)
        # Entries: (t_ns, x, P, u_held_to_reach_t)
        self.history: deque[tuple[int, np.ndarray, np.ndarray, np.ndarray]] = deque()
        self.last_fix_ns: int | None = None
        self.rejects: int = 0
        self.nis_count: int = 0
        self.nis_accepted_count: int = 0
        self.last_nis: float = math.nan

    def status(self, now_ns: int) -> TrackState:
        """Return the current track state at timestamp ``now_ns`` (ns).

        Returns ``ACQUIRING`` before initialization, ``LOST`` if ``age > lost_after_s``,
        ``LOCKED`` if ``age <= locked_hold_s`` and ``rejects == 0``, otherwise ``COASTING``.
        Note that ``LOST`` takes precedence if ``locked_hold_s > lost_after_s``.
        """
        if self.last_fix_ns is None or self.estimator.x is None:
            return TrackState.ACQUIRING
        age_ns = now_ns - self.last_fix_ns
        if age_ns > self.lost_after_ns:
            return TrackState.LOST
        if age_ns <= self.locked_hold_ns and self.rejects == 0:
            return TrackState.LOCKED
        return TrackState.COASTING

    def _trim_history(self, now_ns: int) -> None:
        cutoff = now_ns - self.history_ns
        while len(self.history) > 1 and self.history[0][0] < cutoff:
            self.history.popleft()

    def predict(self, t_ns: int, u: np.ndarray) -> None:
        """Advance the filter to ``t_ns`` (ns) under held command ``u``.

        No-op if uninitialized, history is empty, or ``t_ns`` is not strictly after the
        latest history entry.
        """
        if self.estimator.x is None or self.estimator.P is None or not self.history:
            return
        last_t, _, _, _ = self.history[-1]
        dt = (t_ns - last_t) * 1e-9
        if dt <= 0.0:
            return
        u_arr = np.asarray(u, dtype=float).copy()
        self.estimator.predict(u_arr, dt, max_substep_s=self.config.max_substep_s)
        self.history.append((t_ns, self.estimator.x.copy(), self.estimator.P.copy(), u_arr))
        self._trim_history(t_ns)

    def reset_from_pose(self, t_ns: int, pose6: np.ndarray) -> None:
        """Reset the estimator from a ``(6,)`` pose at ``t_ns`` (ns), keeping prior velocities if set.

        Clears ``fade`` and ``history``, seeds ``u0 = zeros(nu)``, sets ``last_fix_ns = t_ns``,
        and resets ``rejects = 0``.
        """
        x0 = self.estimator.model.state_from_pose(pose6, x_prev=self.estimator.x)
        self.estimator.reset(x0)
        self.fade.clear()
        self.history.clear()
        u0 = np.zeros(self.estimator.model.nu, dtype=float)
        self.history.append((t_ns, self.estimator.x.copy(), self.estimator.P.copy(), u0))
        self.last_fix_ns = t_ns
        self.rejects = 0

    def update(
        self,
        t_ns: int,
        meas: MeasurementModel,
        *,
        reset_pose6: np.ndarray | None = None,
    ) -> UpdateResult:
        """Apply ``meas`` at ``t_ns`` (ns), rewinding if ``t_ns`` is older than the latest step.

        Branches:
            * Uninitialized or lost timeout (``t_ns - last_fix_ns > lost_after_ns``): calls
              :meth:`reset_from_pose` if ``reset_pose6`` is provided, otherwise no-op.
            * Empty history: returns ``UpdateResult(False, False, False, nan, None)``.
            * ``t_ns < history[0][0]``: returns with ``dropped_too_old=True``.
            * NIS rejection: increments ``rejects``; resets if ``rejects >= rejects_to_reset``
              and ``reset_pose6`` is provided, otherwise restores the latest history state.

        Runtime scales with ``len(history)`` calls to :meth:`EvaderEstimator.propagate` during
        rewind and tail re-prediction.
        """
        # Initial acquisition or lost timeout.
        if (
            self.estimator.x is None
            or self.last_fix_ns is None
            or (t_ns - self.last_fix_ns) > self.lost_after_ns
        ):
            if reset_pose6 is not None:
                self.reset_from_pose(t_ns, reset_pose6)
                return UpdateResult(True, True, True, math.nan, None)
            return UpdateResult(False, False, False, math.nan, None)

        if not self.history:
            return UpdateResult(False, False, False, math.nan, None)

        oldest_t = self.history[0][0]
        if t_ns < oldest_t:
            return UpdateResult(False, False, False, math.nan, None, dropped_too_old=True)

        # Find the last history step <= t_ns.
        hist_list = list(self.history)
        idx = len(hist_list) - 1
        while idx > 0 and hist_list[idx][0] > t_ns:
            idx -= 1

        base_t, base_x, base_P, _ = hist_list[idx]
        tail = hist_list[idx + 1 :]
        u_span = tail[0][3] if tail else hist_list[-1][3]

        # Propagate from base_t to t_ns without mutating estimator.
        dt_to_meas = (t_ns - base_t) * 1e-9
        x_at, P_at = self.estimator.propagate(
            base_x, base_P, u_span, dt_to_meas, max_substep_s=self.config.max_substep_s
        )
        before_pose = self.estimator.model.pose_from_state(x_at)

        self.estimator.x = x_at.copy()
        self.estimator.P = P_at.copy()
        nis, accepted, innov = self.estimator.update(meas)
        self.nis_count += 1
        self.last_nis = nis

        if not accepted:
            self.rejects += 1
            if self.rejects >= self.config.rejects_to_reset and reset_pose6 is not None:
                self.reset_from_pose(t_ns, reset_pose6)
                return UpdateResult(True, False, True, nis, innov)
            # Restore latest state from history.
            self.estimator.x = hist_list[-1][1].copy()
            self.estimator.P = hist_list[-1][2].copy()
            return UpdateResult(False, False, False, nis, innov)

        self.nis_accepted_count += 1
        self.rejects = 0
        self.last_fix_ns = t_ns
        after_pose = self.estimator.model.pose_from_state(self.estimator.x)
        self.fade.add(before_pose, after_pose)

        # Re-predict tail steps forward from t_ns.
        new_hist = hist_list[: idx + 1]
        if t_ns > base_t:
            new_hist.append((t_ns, self.estimator.x.copy(), self.estimator.P.copy(), u_span))
        else:
            new_hist[idx] = (
                t_ns,
                self.estimator.x.copy(),
                self.estimator.P.copy(),
                hist_list[idx][3],
            )

        cur_t, cur_x, cur_P = t_ns, self.estimator.x.copy(), self.estimator.P.copy()
        for step_t, _, _, step_u in tail:
            dt = (step_t - cur_t) * 1e-9
            cur_x, cur_P = self.estimator.propagate(
                cur_x, cur_P, step_u, dt, max_substep_s=self.config.max_substep_s
            )
            new_hist.append((step_t, cur_x.copy(), cur_P.copy(), step_u))
            cur_t = step_t

        self.history = deque(new_hist)
        self.estimator.x = cur_x.copy()
        self.estimator.P = cur_P.copy()
        self._trim_history(cur_t)
        return UpdateResult(True, True, False, nis, innov)

    def output(self, now_ns: int) -> tuple[np.ndarray, np.ndarray] | None:
        """Return faded ``(x, P)`` for publishing at ``now_ns``, or None before initialization."""
        if self.estimator.x is None or self.estimator.P is None:
            return None
        return self.fade.output(self.estimator.x, self.estimator.P, now_ns * 1e-9)
