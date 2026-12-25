"""Goal-core edge cases: idle landing and stop-guard priority."""

from __future__ import annotations

from evader_py.guidance.goal_core import (
    ActionStep,
    CommandArm,
    CommandLand,
    CommandMode,
    FinishGoal,
    GoalOutcome,
    HoldPoseOnce,
    PublishFlightPhase,
    SetManagedNodes,
    UavConfig,
    UavGoalCore,
    UavPhase,
    UavSnapshot,
    UgvGoalCore,
    UgvSnapshot,
)

CONFIG = UavConfig(
    pose_rate_hz=50.0, arm_timeout_s=300.0, phase_timeout_s=120.0, shutdown_land_s=45.0
)
FLYING = {"connected": True, "pose_ready": True, "armed": True, "mode": "GUIDED", "in_air": True}


def _running_core() -> UavGoalCore:
    """A core whose goal reached RUN with the quad airborne in GUIDED."""
    core = UavGoalCore(CONFIG)
    assert core.on_goal(valid=True, why="", name="HoverAt") is None
    snap = UavSnapshot(now_s=0.0, **FLYING)
    core.start(snap, 5.0)
    core.on_managed_up_result(None, snap)
    assert core.phase is UavPhase.RUN
    return core


def test_idle_low_power_lands_until_disarmed() -> None:
    """Idle low power lands, waits for disarm, then goes idle."""
    core = UavGoalCore(CONFIG)
    ok, message, effects = core.on_low_power(UavSnapshot(now_s=0.0, armed=True, mode="GUIDED"))
    assert (ok, message) == (None, "")
    assert effects[-1] == CommandLand()
    assert core.phase is UavPhase.LANDING and not core.busy

    assert core.on_land_result(True, UavSnapshot(now_s=0.1, armed=True, mode="LAND")) == []
    assert core.tick(UavSnapshot(now_s=1.0, armed=True, mode="LAND")) == []

    effects = core.tick(UavSnapshot(now_s=2.0, armed=False, mode="LAND"))
    assert effects == [PublishFlightPhase("idle"), SetManagedNodes(False)]
    assert core.phase is UavPhase.IDLE and core.land_ok is True


def test_idle_low_power_land_times_out_armed() -> None:
    """A landing still armed at the phase timeout ends unconfirmed."""
    core = UavGoalCore(CONFIG)
    core.on_low_power(UavSnapshot(now_s=0.0, armed=True, mode="GUIDED"))
    core.on_land_result(True, UavSnapshot(now_s=0.0, armed=True, mode="LAND"))

    core.tick(UavSnapshot(now_s=CONFIG.phase_timeout_s, armed=True, mode="LAND"))
    assert core.phase is UavPhase.IDLE and core.land_ok is False


def test_operator_latch_wins_over_cancel_and_low_power() -> None:
    """Latch, cancel and low power together preempt without a LAND."""
    core = _running_core()
    core.on_latch(True, UavSnapshot(now_s=1.0, **FLYING))
    assert core.request_low_power()

    effects = core.tick(
        UavSnapshot(now_s=1.0, cancel=True, sample=ActionStep(phase="HOLD"), **FLYING)
    )
    assert effects[-1] == FinishGoal(GoalOutcome.PREEMPT, "operator latch")
    assert CommandLand() not in effects
    assert not core.busy and core.phase is UavPhase.IDLE


def test_low_power_during_a_goal_lands_then_finishes() -> None:
    """Low power aborts the run, lands, and finishes only after disarm."""
    core = _running_core()
    core.request_low_power()

    effects = core.tick(UavSnapshot(now_s=1.0, sample=ActionStep(phase="HOLD"), **FLYING))
    assert effects[-1] == CommandLand() and core.busy

    core.on_land_result(True, UavSnapshot(now_s=1.0, **FLYING))
    effects = core.tick(UavSnapshot(now_s=2.0, connected=True, mode="LAND"))
    assert effects[-1] == FinishGoal(GoalOutcome.ABORT, "low power; landed")
    assert not core.busy and not core.airborne


def test_rover_arm_requests_are_half_a_second_apart() -> None:
    """Startup asks to arm at once, then at most every 0.5 s until armed."""
    core = UgvGoalCore(arm_timeout_s=30.0)
    core.on_goal(valid=True, why="", name="DriveTrajectory")
    assert core.start(UgvSnapshot(now_s=0.0, connected=True))[-1] == CommandArm(True)
    assert core.tick(UgvSnapshot(now_s=0.2, connected=True)) == []
    assert core.tick(UgvSnapshot(now_s=0.4, connected=True)) == []
    assert core.tick(UgvSnapshot(now_s=0.5, connected=True)) == [CommandArm(True)]


def test_follow_mode_stays_active_and_returns_to_guided_on_hold() -> None:
    """Airborne FOLLOW is not a mode loss; canceling switches back to GUIDED to hold."""
    following = {**FLYING, "mode": "FOLLOW"}
    core = _running_core()
    effects = core.tick(UavSnapshot(now_s=1.0, sample=ActionStep(phase="FOLLOW"), **following))
    assert (
        core.busy
        and core.phase is UavPhase.RUN
        and not any(isinstance(e, FinishGoal) for e in effects)
    )

    effects = core.tick(
        UavSnapshot(now_s=2.0, cancel=True, sample=ActionStep(phase="FOLLOW"), **following)
    )
    assert CommandMode("GUIDED") in effects
    assert HoldPoseOnce() in effects
    assert effects.index(CommandMode("GUIDED")) < effects.index(HoldPoseOnce())
    assert effects[-1] == FinishGoal(GoalOutcome.CANCEL, "canceled")


def test_low_power_in_follow_mode_lands() -> None:
    """Low power while armed in FOLLOW commands LAND."""
    following = {**FLYING, "mode": "FOLLOW"}
    core = _running_core()
    core.request_low_power()
    effects = core.tick(UavSnapshot(now_s=1.0, sample=ActionStep(phase="FOLLOW"), **following))
    assert effects[-1] == CommandLand() and core.busy
