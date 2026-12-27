"""Goal-core state machines under random vehicle faults, operator input and timing."""

from __future__ import annotations

import pytest

pytest.importorskip("hypothesis")

from hypothesis import settings
from hypothesis import strategies as st
from hypothesis.stateful import RuleBasedStateMachine, invariant, rule

from evader_py.guidance.goal_core import (
    ActionStep,
    CancelDisarm,
    ClearDriveDebug,
    CommandArm,
    CommandLand,
    CommandMode,
    CommandTakeoff,
    Effect,
    FinishGoal,
    GoalOutcome,
    HoldPoseOnce,
    LogPhase,
    PublishFlightPhase,
    ScheduleDisarm,
    SetManagedNodes,
    StopDrive,
    UavConfig,
    UavGoalCore,
    UavPhase,
    UavSnapshot,
    UgvGoalCore,
    UgvPhase,
    UgvSnapshot,
)

CONFIG = UavConfig(
    pose_rate_hz=50.0, arm_timeout_s=300.0, phase_timeout_s=120.0, shutdown_land_s=45.0
)
DT_S = st.sampled_from([0.05, 0.2, 0.5, 2.0, 60.0, 400.0])
STATEFUL = settings(max_examples=300, stateful_step_count=60, database=None, deadline=None)


def _finished(effects: list[Effect]) -> FinishGoal | None:
    """The batch's FinishGoal. It is the last effect, and only one is emitted."""
    finishes = [e for e in effects if isinstance(e, FinishGoal)]
    assert len(finishes) <= 1
    if finishes:
        assert effects[-1] == finishes[0]
        return finishes[0]
    return None


class UavGoalFailureTest(RuleBasedStateMachine):
    """A quad that connects, arms, flies and fails at random while goals come and go."""

    def __init__(self) -> None:
        """Linked, disarmed quad on the ground with a free slot."""
        super().__init__()
        self.core = UavGoalCore(CONFIG)
        self.now = 0.0
        self.vehicle = {
            "connected": True,
            "pose_ready": True,
            "armed": False,
            "mode": "STABILIZE",
            "in_air": False,
        }
        self.flight_phase = ""
        self.cancel = False
        self.accepted = 0
        self.finished = 0

    def snap(self, sample: ActionStep | None = None) -> UavSnapshot:
        """Quad state as the server reads it."""
        return UavSnapshot(
            now_s=self.now,
            flight_phase=self.flight_phase,
            cancel=self.cancel,
            sample=sample,
            alt_m=2.0 if self.vehicle["in_air"] else 0.0,
            **self.vehicle,
        )

    def apply(self, effects: list[Effect], data: st.DataObject) -> None:
        """Apply as the server does: blocking commands feed their result straight back."""
        queue = list(effects)
        while queue:
            effect = queue.pop(0)
            follow: list[Effect] = []
            if isinstance(effect, LogPhase | PublishFlightPhase):
                self.flight_phase = effect.phase
            elif isinstance(effect, HoldPoseOnce):
                self.flight_phase = "HOLD"
            elif isinstance(effect, CommandMode) and data.draw(st.booleans()):
                self.vehicle["mode"] = effect.mode
            elif isinstance(effect, CommandArm) and data.draw(st.booleans()):
                self.vehicle["armed"] = effect.arm
            elif isinstance(effect, SetManagedNodes) and effect.active:
                err = data.draw(st.sampled_from([None, None, "detector inactive"]))
                follow = self.core.on_managed_up_result(err, self.snap())
            elif isinstance(effect, CommandTakeoff):
                ok = data.draw(st.booleans())
                self.vehicle["in_air"] = self.vehicle["in_air"] or ok
                follow = self.core.on_takeoff_result(ok, self.snap())
            elif isinstance(effect, CommandLand):
                ok = data.draw(st.booleans())
                self.vehicle["mode"] = "LAND" if ok else self.vehicle["mode"]
                follow = self.core.on_land_result(ok, self.snap())
            elif isinstance(effect, FinishGoal):
                self.finished += 1
                self.cancel = False
                assert not self.core.busy
            queue = follow + queue
        _finished(effects)

    @rule(valid=st.booleans(), data=st.data())
    def submit_goal(self, valid: bool, data: st.DataObject) -> None:
        """Admit only into a free, unlatched slot, then start the goal."""
        was_free = (
            not self.core.busy and not self.core.latch and self.core.phase is not UavPhase.LANDING
        )
        error = self.core.on_goal(valid=valid, why="bad", name="HoverAt")
        if error is not None:
            assert not (was_free and valid and not self.core.shutting_down)
            return
        assert was_free
        self.accepted += 1
        self.apply(self.core.start(self.snap(), 5.0), data)

    @rule()
    def link_up(self) -> None:
        """MAVROS link and local pose come back."""
        self.vehicle.update(connected=True, pose_ready=True)

    @rule(
        field=st.sampled_from(["connected", "pose_ready", "armed", "in_air"]),
        mode=st.sampled_from(["GUIDED", "LAND", "STABILIZE"]),
        flip_mode=st.booleans(),
    )
    def fault(self, field: str, mode: str, flip_mode: bool) -> None:
        """One link, pose, arming or altitude change, or a mode change, outside our command."""
        if flip_mode:
            self.vehicle["mode"] = mode
        else:
            self.vehicle[field] = not self.vehicle[field]

    @rule(dt=DT_S, n=st.integers(1, 12), done=st.booleans(), data=st.data())
    def ticks(self, dt: float, n: int, done: bool, data: st.DataObject) -> None:
        """``n`` loop periods with no operator input. The run may finish on the last."""
        for i in range(n):
            self.now += dt
            running = self.core.busy and self.core.phase is not UavPhase.LANDING
            latched = self.core.latch
            low_power = self.core.low_power_requested
            sample = ActionStep(done=done and i == n - 1)
            snap = self.snap(sample if self.core.phase is UavPhase.RUN else None)
            effects = self.core.tick(snap)
            if running and latched:
                assert _finished(effects) == FinishGoal(GoalOutcome.PREEMPT, "operator latch")
            if running and CommandLand() in effects:
                assert low_power and not latched and snap.autonomous_armed
            self.apply(effects, data)

    @rule(held=st.booleans(), data=st.data())
    def operator_latch(self, held: bool, data: st.DataObject) -> None:
        """The operator asserts or clears the latch."""
        effects = self.core.on_latch(held, self.snap())
        assert _finished(effects) is None
        self.apply(effects, data)

    @rule()
    def cancel_requested(self) -> None:
        """The client cancels the running goal."""
        if self.core.busy:
            self.cancel = True

    @rule(data=st.data())
    def low_power(self, data: st.DataObject) -> None:
        """``~/low_power``: refused while latched, a request while busy."""
        latched, busy = self.core.latch, self.core.busy
        ok, message, effects = self.core.on_low_power(self.snap())
        if latched:
            assert (ok, message, effects) == (False, "operator latch", [])
        elif busy:
            assert (ok, effects) == (True, []) and self.core.low_power_requested
        self.apply(effects, data)

    @rule(data=st.data())
    def controller_error(self, data: st.DataObject) -> None:
        """An unexpected error aborts and frees the slot."""
        self.apply(self.core.force_abort("boom", self.snap()), data)
        assert not self.core.busy

    @invariant()
    def slot_accounting(self) -> None:
        """Every admitted goal finishes once or still holds the slot."""
        assert self.accepted == self.finished + int(self.core.busy)

    @invariant()
    def idle_slot_means_idle_or_landing(self) -> None:
        """A free slot is idle, or landing with no goal."""
        if not self.core.busy:
            assert self.core.phase in (UavPhase.IDLE, UavPhase.LANDING)
            assert not self.core.low_power_requested

    @invariant()
    def never_parked_between_calls(self) -> None:
        """Blocking results are fed back before control returns."""
        assert not self.core._awaiting


class UgvGoalFailureTest(RuleBasedStateMachine):
    """A rover that links, arms and drives while the link, latch and battery fail at random."""

    def __init__(self) -> None:
        """Linked, disarmed rover with a free slot."""
        super().__init__()
        self.core = UgvGoalCore(arm_timeout_s=30.0)
        self.now = 0.0
        self.connected = True
        self.armed = False
        self.mode = "MANUAL"
        self.battery_low = False
        self.disarm_pending = False
        self.cancel = False
        self.accepted = 0
        self.finished = 0
        self.last_arm_s = -1.0

    def snap(self, drive_done: bool = False) -> UgvSnapshot:
        """Rover state as the server reads it."""
        return UgvSnapshot(
            now_s=self.now,
            connected=self.connected,
            armed=self.armed,
            mode=self.mode,
            battery_low=self.battery_low,
            disarm_pending=self.disarm_pending,
            cancel=self.cancel,
            drive_done=drive_done,
        )

    def apply(self, effects: list[Effect]) -> None:
        """Track disarm scheduling and count finished goals."""
        stop = _finished(effects)
        for effect in effects:
            if isinstance(effect, CommandMode) and self.connected:
                self.mode = effect.mode
            elif isinstance(effect, CommandArm) and self.connected:
                self.armed = effect.arm
            elif isinstance(effect, ScheduleDisarm):
                self.disarm_pending = True
            elif isinstance(effect, CancelDisarm):
                self.disarm_pending = False
        if stop is not None:
            self.finished += 1
            self.cancel = False
            assert not self.core.busy

    def teardown_shape(self, effects: list[Effect], latched: bool) -> None:
        """Teardown neutrals the drive, clears debug, then schedules or drops the disarm."""
        assert effects[-4:-1] == [
            StopDrive(),
            ClearDriveDebug(),
            CancelDisarm() if latched else ScheduleDisarm(),
        ]

    @rule(valid=st.booleans())
    def submit_goal(self, valid: bool) -> None:
        """Admit only into a free, unlatched slot, then start the goal."""
        was_free = not self.core.busy and not self.core.latch
        error, effects = self.core.on_goal(valid=valid, why="bad", name="DriveTrajectory")
        if error is not None:
            assert effects == [] and not (was_free and valid)
            return
        assert was_free and effects == [CancelDisarm()]
        self.accepted += 1
        self.apply(effects)
        effects = self.core.start(self.snap())
        self.last_arm_s = self.now if CommandArm(True) in effects else -1.0
        if _finished(effects) is not None:
            assert not self.connected
            self.teardown_shape(effects, self.core.latch)
        self.apply(effects)

    @rule(field=st.sampled_from(["connected", "armed", "battery_low"]))
    def fault(self, field: str) -> None:
        """One link, arming or battery change outside our command."""
        setattr(self, field, not getattr(self, field))

    @rule(dt=DT_S, n=st.integers(1, 12), done=st.booleans())
    def ticks(self, dt: float, n: int, done: bool) -> None:
        """``n`` loop periods with no operator input. The playback may finish on the last."""
        for i in range(n):
            self.now += dt
            busy, latched = self.core.busy, self.core.latch
            drive_done = done and i == n - 1 and self.core.phase is UgvPhase.DRIVE
            effects = self.core.tick(self.snap(drive_done=drive_done))
            if busy and latched:
                assert _finished(effects) == FinishGoal(GoalOutcome.PREEMPT, "operator latch")
            if _finished(effects) is not None:
                self.teardown_shape(effects, latched)
            if CommandArm(True) in effects:
                assert self.last_arm_s < 0 or self.now - self.last_arm_s >= 0.5
                self.last_arm_s = self.now
            self.apply(effects)

    @rule(held=st.booleans())
    def operator_latch(self, held: bool) -> None:
        """Latch arming never ignores a down link or a low battery."""
        effects = self.core.on_latch(held, self.snap())
        if self.battery_low or not self.connected:
            assert CommandArm(True) not in effects
        self.apply(effects)

    @rule()
    def health_tick(self) -> None:
        """The health tick never arms on a low battery or disarms a running goal."""
        effects = self.core.on_health_tick(self.snap())
        if self.battery_low:
            assert CommandArm(True) not in effects
        if self.core.busy:
            assert ScheduleDisarm() not in effects
        self.apply(effects)

    @rule()
    def cancel_requested(self) -> None:
        """The client cancels the running goal."""
        if self.core.busy:
            self.cancel = True

    @rule()
    def low_power(self) -> None:
        """``~/low_power``: refused while latched, a request while busy, else disarm."""
        latched, busy = self.core.latch, self.core.busy
        ok, message, effects = self.core.on_low_power(self.snap())
        if latched:
            assert (ok, message, effects) == (False, "operator latch", [])
        elif busy:
            assert (ok, effects) == (True, []) and self.core.low_power_requested
        else:
            assert CommandArm(False) in effects
        self.apply(effects)

    @rule()
    def controller_error(self) -> None:
        """An unexpected error aborts and frees the slot."""
        effects = self.core.force_abort("boom", self.snap())
        if effects:
            assert effects[-1] == FinishGoal(GoalOutcome.ABORT, "boom")
        self.apply(effects)
        assert not self.core.busy

    @invariant()
    def slot_accounting(self) -> None:
        """Every admitted goal finishes once or still holds the slot."""
        assert self.accepted == self.finished + int(self.core.busy)

    @invariant()
    def idle_slot_means_idle_phase(self) -> None:
        """A free slot is idle."""
        if not self.core.busy:
            assert self.core.phase is UgvPhase.IDLE and not self.core.low_power_requested


TestUavGoalFailure = STATEFUL(UavGoalFailureTest).TestCase
TestUgvGoalFailure = STATEFUL(UgvGoalFailureTest).TestCase
