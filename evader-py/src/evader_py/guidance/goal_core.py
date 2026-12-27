"""Goal-server state machines with no ROS dependency.

A core holds the single goal slot, the operator latch, authority/preemption
state, and the goal phase. The caller passes a snapshot of the vehicle under
its lock and applies the returned effects after releasing it. A blocking command
(managed-node activation, takeoff, LAND) parks the core until the caller feeds
its result back.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum, IntEnum


class GoalAuthority(IntEnum):
    """Authority tier for goal preemption and cross-client cancellation."""

    MISSION = 0
    AUTONOMY = 1
    OPERATOR = 2


def parse_authority(value: int | GoalAuthority) -> GoalAuthority:
    """Validate and convert an integer or ``GoalAuthority`` to ``GoalAuthority``."""
    try:
        return GoalAuthority(int(value))
    except (TypeError, ValueError) as exc:
        raise ValueError(f"invalid goal authority {value!r}") from exc


def can_preempt(incoming: GoalAuthority, active: GoalAuthority) -> bool:
    """True when ``incoming`` may preempt an active goal at ``active`` authority.

    ``AUTONOMY`` preempts ``MISSION`` and ``AUTONOMY``; ``OPERATOR`` preempts all.
    ``MISSION`` never preempts an active goal.
    """
    if incoming is GoalAuthority.MISSION:
        return False
    return incoming >= active


def can_cancel(caller: GoalAuthority, active: GoalAuthority) -> bool:
    """True when ``caller`` may cancel an active goal at ``active`` authority."""
    return caller >= active


class GoalOutcome(Enum):
    """How a goal ended."""

    SUCCESS = "success"
    CANCEL = "cancel"
    ABORT = "abort"
    PREEMPT = "preempt"


@dataclass(frozen=True)
class GoalStopReason:
    """Why a goal is leaving its current stage."""

    outcome: GoalOutcome
    reason: str


@dataclass
class ActionStep:
    """One run-loop sample."""

    done: bool = False
    phase: str = ""
    distance_m: float = math.nan


def admission_error(
    *,
    latch: bool,
    busy: bool,
    valid: bool,
    why: str,
    authority: GoalAuthority = GoalAuthority.MISSION,
    active_authority: GoalAuthority | None = None,
    preempt_pending: bool = False,
) -> str | None:
    """Rejection reason, or None when the goal may claim or preempt the single slot.

    The operator latch, slot/authority conflicts, and validation are checked in
    that order.
    """
    if latch:
        return "operator latch"
    if busy:
        if preempt_pending:
            return "preemption already in progress"
        if active_authority is None or not can_preempt(authority, active_authority):
            if active_authority is not None and authority < active_authority:
                return "higher authority goal is running"
            return "another goal is running"
    if not valid:
        return why or "invalid"
    return None


AUTONOMOUS_MODES = frozenset({"GUIDED", "FOLLOW"})


def land_on_exit(
    reason: str,
    armed: bool,
    mode: str,
    *,
    run_modes: frozenset[str] = AUTONOMOUS_MODES,
) -> bool:
    """Land for a low-power request while armed in an autonomous mode.

    A finished or canceled goal leaves an airborne quad hovering. Arrival at the
    hover point is not a land condition.
    """
    if not armed or mode not in run_modes:
        return False
    return reason == "low power"


# Effects. The caller performs each one outside its lock, in list order.


@dataclass(frozen=True)
class Log:
    """A log line at ``level``."""

    level: str
    message: str


@dataclass(frozen=True)
class LogPhase:
    """Record ``phase`` and log it once."""

    phase: str


@dataclass(frozen=True)
class PublishFlightPhase:
    """``idle`` publishes the idle phase; ``LAND`` publishes IDLE mode in phase LAND."""

    phase: str


@dataclass(frozen=True)
class RequestPoseRates:
    """Ask MAVROS for local-position messages at ``rate_hz``."""

    rate_hz: float


@dataclass(frozen=True)
class SetManagedNodes:
    """``active=True`` blocks; feed its error to ``on_managed_up_result``."""

    active: bool


@dataclass(frozen=True)
class CommandMode:
    """Request a flight mode."""

    mode: str


@dataclass(frozen=True)
class CommandArm:
    """Request arm or disarm."""

    arm: bool


@dataclass(frozen=True)
class CommandTakeoff:
    """Blocks; feed its result to ``on_takeoff_result``."""

    climb_m: float


@dataclass(frozen=True)
class CommandLand:
    """Blocks; feed its result to ``on_land_result``."""


@dataclass(frozen=True)
class HoldPoseOnce:
    """Publish HOLD and send at most one hold pose."""


@dataclass(frozen=True)
class BeginControllerRun:
    """Start the active controller's run phase at ``now_s``."""

    now_s: float


@dataclass(frozen=True)
class DisarmController:
    """Disarm and drop the active controller."""


@dataclass(frozen=True)
class PublishUavFeedback:
    """Publish action feedback built from ``sample``."""

    sample: ActionStep


@dataclass(frozen=True)
class StopDrive:
    """Stop driving the rover and release manual control."""


@dataclass(frozen=True)
class ClearDriveDebug:
    """Clear the drive debug markers."""


@dataclass(frozen=True)
class ScheduleDisarm:
    """Disarm after the post-goal delay."""


@dataclass(frozen=True)
class CancelDisarm:
    """Drop a pending delayed disarm."""


@dataclass(frozen=True)
class FinishGoal:
    """Finish the action with ``outcome`` and ``reason``."""

    outcome: GoalOutcome
    reason: str


Effect = (
    Log
    | LogPhase
    | PublishFlightPhase
    | RequestPoseRates
    | SetManagedNodes
    | CommandMode
    | CommandArm
    | CommandTakeoff
    | CommandLand
    | HoldPoseOnce
    | BeginControllerRun
    | DisarmController
    | PublishUavFeedback
    | StopDrive
    | ClearDriveDebug
    | ScheduleDisarm
    | CancelDisarm
    | FinishGoal
)


class _Slot:
    """One goal slot with authority-based preemption, operator latch, cancel, and low power."""

    def __init__(self) -> None:
        self.busy = False
        self.latch = False
        self.low_power_requested = False
        self.preempt_requested = False
        self.cancel_requested = False
        self.authority: GoalAuthority | None = None
        self._name = ""
        self._pending: tuple[str, GoalAuthority] | None = None

    @property
    def goal_name(self) -> str:
        """The active goal's name, or ``idle`` when the slot is free."""
        return self._name if self.busy else "idle"

    @property
    def preempt_pending(self) -> bool:
        """True while an accepted preempting goal is waiting for the active goal to exit."""
        return self._pending is not None

    def admit(
        self,
        *,
        valid: bool,
        why: str,
        name: str,
        authority: GoalAuthority = GoalAuthority.MISSION,
    ) -> str | None:
        """Claim or schedule preemption of the slot, or return why the goal is rejected."""
        error = admission_error(
            latch=self.latch,
            busy=self.busy,
            valid=valid,
            why=why,
            authority=authority,
            active_authority=self.authority,
            preempt_pending=self._pending is not None,
        )
        if error is not None:
            return error
        if self.busy:
            self.preempt_requested = True
            self._pending = (name, authority)
        else:
            self.busy = True
            self._name = name
            self.authority = authority
        return None

    def on_cancel(self, authority: GoalAuthority) -> tuple[bool, str]:
        """Request cancellation of the active goal if ``authority`` outranks or matches it."""
        if not self.busy:
            return False, "no active goal"
        target = self._pending[1] if self._pending is not None else self.authority
        if target is not None and not can_cancel(authority, target):
            return False, "insufficient authority"
        self.cancel_requested = True
        return True, "cancel requested"

    def request_low_power(self) -> bool:
        """Ask the running goal to stop for low power. False when the slot is free."""
        if not self.busy:
            return False
        self.low_power_requested = True
        return True

    def release(self) -> None:
        """Free the slot, or hand it directly to a pending preempting goal."""
        self.low_power_requested = False
        self.preempt_requested = False
        self.cancel_requested = False
        if self._pending is not None:
            self._name, self.authority = self._pending
            self._pending = None
            self.busy = True
        else:
            self.busy = False
            self._name = ""
            self.authority = None

    def _set_latch(self, held: bool) -> list[Effect] | None:
        """Log line for a latch change, or None when it did not change."""
        if held == self.latch:
            return None
        self.latch = held
        return [Log("info", "operator latch asserted" if held else "operator latch cleared")]

    def _guard(self, cancel: bool, lost: str | None) -> tuple[GoalStopReason | None, bool]:
        """Stop checks in priority order: latch, preempt, cancel, low power, vehicle lost.

        Returns ``(stop_reason, handoff)`` where ``handoff`` is True only for a
        same-vehicle goal preemption.
        """
        if self.latch:
            return GoalStopReason(GoalOutcome.PREEMPT, "operator latch"), False
        if self.preempt_requested:
            return GoalStopReason(GoalOutcome.PREEMPT, "preempted"), True
        if cancel or self.cancel_requested:
            return GoalStopReason(GoalOutcome.CANCEL, "canceled"), False
        if self.low_power_requested:
            return GoalStopReason(GoalOutcome.ABORT, "low power"), False
        if lost:
            return GoalStopReason(GoalOutcome.ABORT, lost), False
        return None, False


# Rover.


class UgvPhase(Enum):
    """Rover goal phase."""

    IDLE = "idle"
    ARM = "ARM"
    DRIVE = "DRIVE"


@dataclass(frozen=True)
class UgvSnapshot:
    """Rover state read once per tick."""

    now_s: float
    connected: bool = False
    armed: bool = False
    mode: str = "MANUAL"
    battery_low: bool = False
    disarm_pending: bool = False
    cancel: bool = False
    drive_done: bool = False


class UgvGoalCore(_Slot):
    """Enter target mode, arm, and run until done. Teardown neutrals and disarms later."""

    ARM_RETRY_S = 0.5

    def __init__(self, arm_timeout_s: float, link: str = "/ugv/mavros") -> None:
        """Idle, with the arm timeout and the MAVROS link name for log lines."""
        super().__init__()
        self.arm_timeout_s = arm_timeout_s
        self.link = link
        self.phase = UgvPhase.IDLE
        self._target_mode = "MANUAL"
        self._deadline = 0.0
        self._next_arm = -math.inf

    @property
    def goal_phase(self) -> str:
        """Target AP mode (or DRIVE) while active, otherwise idle."""
        if self.phase is UgvPhase.DRIVE:
            return self._target_mode or "DRIVE"
        return "idle"

    def on_goal(
        self,
        *,
        valid: bool,
        why: str,
        name: str,
        authority: GoalAuthority = GoalAuthority.MISSION,
    ) -> tuple[str | None, list[Effect]]:
        """Admission. An accept drops a post-goal disarm."""
        error = self.admit(valid=valid, why=why, name=name, authority=authority)
        return error, [] if error else [CancelDisarm()]

    def start(self, snap: UgvSnapshot, *, target_mode: str = "MANUAL") -> list[Effect]:
        """Begin the accepted goal: refuse a down link, otherwise set mode and arm."""
        self._target_mode = target_mode
        effects: list[Effect] = [CancelDisarm()]
        if not snap.connected:
            effects.append(Log("warning", f"{self.link} disconnected; arm refused"))
            return effects + self._teardown(GoalStopReason(GoalOutcome.ABORT, "ugv arm failed"))
        self.phase = UgvPhase.ARM
        self._deadline = snap.now_s + self.arm_timeout_s
        self._next_arm = -math.inf
        return effects + self.tick(snap)

    def tick(self, snap: UgvSnapshot) -> list[Effect]:
        """Stop guards, then the phase's own check."""
        if self.phase is UgvPhase.IDLE:
            return []
        lost: str | None = None
        if self.phase is UgvPhase.DRIVE:
            if not snap.armed:
                lost = "ugv disarmed"
            elif self._target_mode and snap.mode != self._target_mode:
                lost = f"ugv left {self._target_mode}"
        stop, handoff = self._guard(snap.cancel, lost)
        if stop is not None:
            return self._teardown(stop, handoff=handoff)
        if self.phase is UgvPhase.DRIVE:
            if snap.drive_done:
                return self._teardown(GoalStopReason(GoalOutcome.SUCCESS, "complete"))
            return []
        mode_ok = not self._target_mode or snap.mode == self._target_mode
        if snap.armed and mode_ok:
            self.phase = UgvPhase.DRIVE
            return []
        if snap.now_s > self._deadline or not snap.connected:
            return self._teardown(GoalStopReason(GoalOutcome.ABORT, "ugv arm failed"))
        if snap.now_s >= self._next_arm:
            self._next_arm = snap.now_s + self.ARM_RETRY_S
            return [CommandMode(self._target_mode) if not mode_ok else CommandArm(True)]
        return []

    def force_abort(self, reason: str, snap: UgvSnapshot) -> list[Effect]:
        """Abort after an unexpected error. Nothing when the slot is already free."""
        del snap
        if not self.busy:
            return []
        return self._teardown(GoalStopReason(GoalOutcome.ABORT, reason))

    def on_latch(self, held: bool, snap: UgvSnapshot) -> list[Effect]:
        """Switch to MANUAL and arm on latch when healthy; schedule a disarm on release when idle."""
        effects = self._set_latch(held)
        if effects is None:
            return []
        if held:
            mode_fx = [CommandMode("MANUAL")] if snap.connected and snap.mode != "MANUAL" else []
            return [*effects, CancelDisarm(), *mode_fx, *self._arm_if_healthy(snap)]
        if not self.busy:
            effects.append(ScheduleDisarm())
        return effects

    def on_health_tick(self, snap: UgvSnapshot) -> list[Effect]:
        """Retry arming while latched; schedule a disarm when armed and idle."""
        if not snap.connected:
            return []
        if self.latch:
            return self._arm_if_healthy(snap)
        if snap.armed and not self.busy and not snap.disarm_pending:
            return [ScheduleDisarm()]
        return []

    def on_low_power(self, snap: UgvSnapshot) -> tuple[bool, str, list[Effect]]:
        """Success, message and effects for ``~/low_power``. Refused while latched."""
        if self.latch:
            return False, "operator latch", []
        if self.request_low_power():
            return True, "low power requested", []
        effects: list[Effect] = [StopDrive()]
        if snap.connected and snap.mode != "MANUAL":
            effects.append(CommandMode("HOLD"))
        effects.extend([CancelDisarm(), CommandArm(False)])
        return True, "neutral, disarm sent", effects

    def _arm_if_healthy(self, snap: UgvSnapshot) -> list[Effect]:
        if snap.connected and not snap.armed and not snap.battery_low:
            return [CommandArm(True)]
        return []

    def _teardown(self, stop: GoalStopReason, *, handoff: bool = False) -> list[Effect]:
        self.phase = UgvPhase.IDLE
        effects: list[Effect] = [StopDrive(), ClearDriveDebug()]
        if not handoff:
            if self.latch:
                if self._target_mode != "MANUAL":
                    effects.append(CommandMode("MANUAL"))
                effects.append(CancelDisarm())
            else:
                if self._target_mode != "MANUAL":
                    effects.append(CommandMode("HOLD"))
                effects.append(ScheduleDisarm())
        effects.append(FinishGoal(stop.outcome, stop.reason))
        self.release()
        return effects


# Quad.


class UavPhase(Enum):
    """Quad goal phase."""

    IDLE = "idle"
    CONNECT = "CONNECT"
    POSE = "POSE"
    MANAGED_UP = "MANAGED_UP"
    ARM = "ARM"
    TAKEOFF = "TAKEOFF"
    RUN = "RUN"
    LANDING = "LAND"


@dataclass(frozen=True)
class UavConfig:
    """Quad timing and rate parameters."""

    pose_rate_hz: float
    arm_timeout_s: float
    phase_timeout_s: float
    shutdown_land_s: float


@dataclass(frozen=True)
class UavSnapshot:
    """Quad state read once per tick."""

    now_s: float
    connected: bool = False
    pose_ready: bool = False
    armed: bool = False
    mode: str = ""
    in_air: bool = False
    alt_m: float = math.nan
    flight_phase: str = ""
    distance_m: float = math.nan
    cancel: bool = False
    sample: ActionStep | None = None

    @property
    def guided_armed(self) -> bool:
        """Armed in GUIDED."""
        return self.armed and self.mode == "GUIDED"

    @property
    def autonomous_armed(self) -> bool:
        """Armed in GUIDED or FOLLOW."""
        return self.armed and self.mode in AUTONOMOUS_MODES


# Phase name logged while the core waits in each phase.
_LABEL = {
    UavPhase.CONNECT: "CONNECT",
    UavPhase.POSE: "CONNECT",
    UavPhase.ARM: "ARM",
    UavPhase.TAKEOFF: "TAKEOFF",
}


class UavGoalCore(_Slot):
    """Connect, activate managed nodes, arm, take off, run, then hold, idle or land."""

    def __init__(self, config: UavConfig) -> None:
        """Idle and on the ground."""
        super().__init__()
        self.config = config
        self.phase = UavPhase.IDLE
        self.airborne = False
        self.shutting_down = False
        self.land_ok: bool | None = None
        self._climb_m = 0.0
        self._run_modes: frozenset[str] = AUTONOMOUS_MODES
        self._deadline = 0.0
        self._timeout_s = 0.0
        self._next_cmd = 0.0
        self._awaiting = False
        self._stop: GoalStopReason | None = None

    def on_goal(
        self,
        *,
        valid: bool,
        why: str,
        name: str,
        authority: GoalAuthority = GoalAuthority.MISSION,
    ) -> str | None:
        """Admission. Shutdown and a landing refuse every goal."""
        if self.shutting_down:
            valid, why = False, "shutting down"
        elif self.phase is UavPhase.LANDING:
            valid, why = False, "landing"
        return self.admit(valid=valid, why=why, name=name, authority=authority)

    def begin_shutdown(self) -> bool:
        """Refuse new goals from now on. False when shutdown already began."""
        if self.shutting_down:
            return False
        self.shutting_down = True
        return True

    def start(
        self,
        snap: UavSnapshot,
        climb_m: float,
        *,
        run_modes: frozenset[str] = AUTONOMOUS_MODES,
    ) -> list[Effect]:
        """Begin the accepted goal at CONNECT."""
        self.airborne = False
        self._climb_m = climb_m
        self._run_modes = run_modes
        return self._enter(UavPhase.CONNECT, snap, self.config.phase_timeout_s) + self.tick(snap)

    def tick(self, snap: UavSnapshot) -> list[Effect]:
        """Stop guards, then the phase's own check. Parked on a blocking command: nothing."""
        if self._awaiting or self.phase is UavPhase.IDLE:
            return []
        if self.phase is UavPhase.LANDING:
            return self._tick_landing(snap)
        in_run_mode = snap.armed and snap.mode in self._run_modes
        lost = (
            f"quad left {'/'.join(sorted(self._run_modes))} or disarmed"
            if self.airborne and not in_run_mode
            else None
        )
        stop, handoff = self._guard(snap.cancel, lost)
        if stop is not None:
            return self._teardown(stop, snap, handoff=handoff)
        if self.phase is UavPhase.RUN:
            if snap.sample is None:
                return []
            effects: list[Effect] = [PublishUavFeedback(snap.sample)]
            if snap.sample.done:
                effects += self._teardown(GoalStopReason(GoalOutcome.SUCCESS, "complete"), snap)
            return effects
        return self._wait(snap)

    def on_managed_up_result(self, error: str | None, snap: UavSnapshot) -> list[Effect]:
        """Managed nodes are up, or abort with their error."""
        if not (self._awaiting and self.phase is UavPhase.MANAGED_UP):
            return []
        self._awaiting = False
        if error:
            return self._teardown(GoalStopReason(GoalOutcome.ABORT, error), snap)
        self._next_cmd = 0.0
        return self._enter(UavPhase.ARM, snap, self.config.arm_timeout_s) + self.tick(snap)

    def on_takeoff_result(self, ok: bool, snap: UavSnapshot) -> list[Effect]:
        """Wait for the climb, or abort a rejected takeoff."""
        if not (self._awaiting and self.phase is UavPhase.TAKEOFF):
            return []
        self._awaiting = False
        if not ok:
            return self._teardown(GoalStopReason(GoalOutcome.ABORT, "TAKEOFF: rejected"), snap)
        return self._enter(UavPhase.TAKEOFF, snap, self.config.phase_timeout_s) + self.tick(snap)

    def on_land_result(self, ok: bool, snap: UavSnapshot) -> list[Effect]:
        """Wait for disarm, or end a rejected LAND."""
        if not (self._awaiting and self.phase is UavPhase.LANDING):
            return []
        self._awaiting = False
        return self._tick_landing(snap) if ok else self._end_landing(False)

    def start_landing(self, snap: UavSnapshot, timeout_s: float) -> list[Effect] | None:
        """Land with no goal running. None when a landing is already in progress."""
        if self.phase is UavPhase.LANDING:
            return None
        self._stop = None
        return self._begin_landing(snap, timeout_s)

    def force_abort(self, reason: str, snap: UavSnapshot) -> list[Effect]:
        """Abort after an unexpected error. A failure during teardown finishes at once."""
        if not self.busy:
            return []
        self._awaiting = False
        if self.phase is UavPhase.LANDING:
            prior = self._stop.reason if self._stop is not None else reason
            stop = GoalStopReason(GoalOutcome.ABORT, f"{prior}; teardown failed: {reason}")
            return self._go_idle() + self._finish(stop)
        return self._teardown(GoalStopReason(GoalOutcome.ABORT, reason), snap)

    def on_latch(self, held: bool, snap: UavSnapshot) -> list[Effect]:
        """A latch asserted with no goal running ends the hold, as a preempt does."""
        effects = self._set_latch(held)
        if effects is None:
            return []
        if held and not self.busy and snap.flight_phase not in ("", "idle"):
            effects += self._go_idle()
        return effects

    def on_low_power(self, snap: UavSnapshot) -> tuple[bool | None, str, list[Effect]]:
        """Success, message and effects for ``~/low_power`` and ``~/land``.

        Success None means a landing started: the caller drives it with ``tick``
        and replies from ``land_ok``.
        """
        if self.latch:
            return False, "operator latch", []
        if self.request_low_power():
            return True, "low power requested", []
        at_alt = snap.in_air or snap.alt_m >= 0.5
        if not snap.armed and not at_alt:
            return True, "already on ground", []
        effects = self.start_landing(snap, self.config.phase_timeout_s)
        if effects is None:
            return True, "already landing", []
        return None, "", effects

    def _enter(self, phase: UavPhase, snap: UavSnapshot, timeout_s: float) -> list[Effect]:
        self.phase = phase
        self._deadline = snap.now_s + timeout_s
        self._timeout_s = timeout_s
        return [LogPhase(_LABEL[phase])]

    def _wait(self, snap: UavSnapshot) -> list[Effect]:
        done = {
            UavPhase.CONNECT: snap.connected,
            UavPhase.POSE: snap.pose_ready,
            UavPhase.ARM: snap.guided_armed,
            UavPhase.TAKEOFF: snap.in_air,
        }[self.phase]
        if done:
            return self._next(snap)
        label = _LABEL[self.phase]
        if snap.now_s > self._deadline:
            reason = f"{label}: timeout after {self._timeout_s:.0f} s"
            return self._teardown(GoalStopReason(GoalOutcome.ABORT, reason), snap)
        effects = self._poke_guided(snap) if self.phase is UavPhase.ARM else []
        dist = snap.distance_m if self.phase is UavPhase.TAKEOFF else math.nan
        effects.append(PublishUavFeedback(ActionStep(phase=label, distance_m=dist)))
        return effects

    def _next(self, snap: UavSnapshot) -> list[Effect]:
        if self.phase is UavPhase.CONNECT:
            effects: list[Effect] = [RequestPoseRates(self.config.pose_rate_hz)]
            return (
                effects
                + self._enter(UavPhase.POSE, snap, self.config.phase_timeout_s)
                + self.tick(snap)
            )
        if self.phase is UavPhase.POSE:
            self.phase, self._awaiting = UavPhase.MANAGED_UP, True
            return [PublishFlightPhase("idle"), SetManagedNodes(True)]
        if self.phase is UavPhase.ARM and not snap.in_air:
            self.phase, self._awaiting = UavPhase.TAKEOFF, True
            return [CommandTakeoff(self._climb_m)]
        self.airborne = True
        self.phase = UavPhase.RUN
        return [BeginControllerRun(snap.now_s)]

    def _poke_guided(self, snap: UavSnapshot) -> list[Effect]:
        """One GUIDED or arm request, with a gap so the autopilot is not flooded."""
        if snap.now_s < self._next_cmd:
            return []
        if snap.mode != "GUIDED":
            self._next_cmd = snap.now_s + 0.5
            return [CommandMode("GUIDED")]
        if not snap.armed:
            self._next_cmd = snap.now_s + 2.0
            return [CommandArm(True)]
        return []

    def _teardown(
        self, stop: GoalStopReason, snap: UavSnapshot, *, handoff: bool = False
    ) -> list[Effect]:
        if handoff:
            return [DisarmController(), *self._finish(stop)]
        land = land_on_exit(stop.reason, snap.armed, snap.mode, run_modes=self._run_modes)
        in_run_mode = snap.armed and snap.mode in self._run_modes
        hold = (
            not land and stop.outcome is not GoalOutcome.PREEMPT and self.airborne and in_run_mode
        )
        effects: list[Effect] = []
        if hold:
            if snap.mode != "GUIDED":
                effects.append(CommandMode("GUIDED"))
            effects.append(HoldPoseOnce())
        effects.append(DisarmController())
        if land:
            self._stop = stop
            return effects + self._begin_landing(snap, self.config.phase_timeout_s)
        if not hold:
            effects += self._go_idle()
        return effects + self._finish(stop)

    def _begin_landing(self, snap: UavSnapshot, timeout_s: float) -> list[Effect]:
        self.phase = UavPhase.LANDING
        self._deadline = snap.now_s + timeout_s
        self._awaiting = True
        self.land_ok = None
        return [PublishFlightPhase("LAND"), LogPhase("LAND"), CommandLand()]

    def _tick_landing(self, snap: UavSnapshot) -> list[Effect]:
        if not snap.armed:
            return self._end_landing(True)
        if snap.now_s >= self._deadline:
            return self._end_landing(False)
        return []

    def _end_landing(self, ok: bool) -> list[Effect]:
        self.land_ok = ok
        effects = self._go_idle()
        stop, self._stop = self._stop, None
        if stop is None:
            self.phase = UavPhase.IDLE
            return effects
        suffix = "; landed" if ok else "; land timeout"
        return effects + self._finish(GoalStopReason(stop.outcome, stop.reason + suffix))

    def _go_idle(self) -> list[Effect]:
        self.airborne = False
        return [PublishFlightPhase("idle"), SetManagedNodes(False)]

    def _finish(self, stop: GoalStopReason) -> list[Effect]:
        self.phase = UavPhase.IDLE
        self._stop = None
        self.release()
        return [FinishGoal(stop.outcome, stop.reason)]
