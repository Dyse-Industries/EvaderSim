"""GoalProgram abstraction and built-in goal programs (HoverAt, FollowCar)."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass
from enum import StrEnum
from typing import TYPE_CHECKING, Any, Protocol

if TYPE_CHECKING:
    from geometry_msgs.msg import PoseStamped, Twist
else:
    PoseStamped = Any
    Twist = Any


class SetpointMode(StrEnum):
    """Setpoint primitive streamed by uav_setpoint_controller."""

    IDLE = "idle"
    POSE = "pose"
    VELOCITY = "velocity"
    FOLLOW = "follow"


@dataclass(frozen=True)
class SetpointDirective:
    """Control primitive and optional payload for one tick."""

    mode: SetpointMode
    target: PoseStamped | None = None
    velocity: Twist | None = None


@dataclass(frozen=True)
class PhaseOutcome:
    """Result of one GoalProgram.tick()."""

    phase: str
    setpoint: SetpointDirective
    distance_m: float = math.nan
    done: bool = False
    timeout_s: float | None = None


@dataclass(frozen=True)
class GoalContext:
    """Snapshot passed to GoalProgram.tick()."""

    now_s: float
    phase_elapsed_s: float
    pose: PoseStamped | None
    arrive_radius_m: float
    follow_distance_m: Callable[[], float]


class GoalProgram(Protocol):
    """Per-goal custom phase state machine."""

    name: str
    climb_height_m: float
    initial_phase: str

    def tick(self, phase: str, ctx: GoalContext) -> PhaseOutcome:
        """Advance one tick in ``phase`` and return the next phase + setpoint."""
        ...


class HoverAtProgram:
    """Fly to target pose (GOTO) and hold for hold_s (HOLD), then revert to HOVER."""

    name = "hover_at"
    initial_phase = "GOTO"

    def __init__(
        self,
        target: PoseStamped,
        hold_s: float,
        *,
        phase_timeout_s: float,
    ) -> None:
        """Store the target pose, hold time, and per-phase timeout."""
        self.target = target
        self.hold_s = float(hold_s)
        self.climb_height_m = float(target.pose.position.z)
        self._phase_timeout_s = float(phase_timeout_s)

    def _dist(self, pose: PoseStamped | None) -> float:
        if pose is None:
            return math.inf
        a, b = pose.pose.position, self.target.pose.position
        return math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))

    def tick(self, phase: str, ctx: GoalContext) -> PhaseOutcome:
        """GOTO -> HOLD -> done (reverts to server HOVER)."""
        dist = self._dist(ctx.pose)
        directive = SetpointDirective(SetpointMode.POSE, target=self.target)
        if phase == "GOTO":
            if dist < ctx.arrive_radius_m:
                return PhaseOutcome(
                    "HOLD",
                    directive,
                    distance_m=dist,
                    timeout_s=self.hold_s + self._phase_timeout_s,
                )
            return PhaseOutcome("GOTO", directive, distance_m=dist, timeout_s=self._phase_timeout_s)
        done = ctx.phase_elapsed_s >= self.hold_s
        return PhaseOutcome(
            "HOLD",
            directive,
            distance_m=dist,
            done=done,
            timeout_s=self.hold_s + self._phase_timeout_s,
        )


class FollowCarProgram:
    """Follow the rover for duration_s (FOLLOW), then revert to HOVER."""

    name = "follow_car"
    initial_phase = "FOLLOW"

    def __init__(
        self,
        duration_s: float,
        climb_height_m: float,
        *,
        phase_timeout_s: float,
    ) -> None:
        """Store the follow duration, climb height, and per-phase timeout."""
        self.duration_s = float(duration_s)
        self.climb_height_m = float(climb_height_m)
        self._phase_timeout_s = float(phase_timeout_s)

    def tick(self, phase: str, ctx: GoalContext) -> PhaseOutcome:
        """Stream FOLLOW until duration_s elapses, then done (reverts to server HOVER)."""
        del phase
        dist = ctx.follow_distance_m()
        done = ctx.phase_elapsed_s >= self.duration_s
        return PhaseOutcome(
            "FOLLOW",
            SetpointDirective(SetpointMode.FOLLOW),
            distance_m=dist,
            done=done,
            timeout_s=self.duration_s + self._phase_timeout_s,
        )
