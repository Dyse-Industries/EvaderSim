"""Four-stage goal server: operator latch, startup, run, teardown. One goal at a time.

The run loop sleeps on the node clock. That wait does not spin. Callbacks share
one reentrant group on a ``MultiThreadedExecutor``, so the operator latch or a
cancel is handled on another thread while the loop is asleep. Only the operator
asserts that latch.
"""

from __future__ import annotations

import math
import threading
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
from typing import Any

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor
from rclpy.action import GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from evader_ros.diagnostics import DiagnosticsPublisher
from evader_ros.mavros import BatteryMonitor, battery_is_low
from evader_ros.qos import LATCHED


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
class Step:
    """One run-loop sample."""

    done: bool = False
    phase: str = ""
    distance_m: float = math.nan


def admission_error(*, latch: bool, busy: bool, valid: bool, why: str) -> str | None:
    """Rejection reason, or None when the goal may claim the single slot.

    The operator latch, a running goal, and a failed validation are checked in
    that order.
    """
    if latch:
        return "operator latch"
    if busy:
        return "another goal is running"
    if not valid:
        return why or "invalid"
    return None


def finish_action(goal: Any, result: Any, outcome: GoalOutcome, reason: str) -> Any:
    """Write the result and move the goal handle to the matching terminal state.

    The outcome decides the transition. A cancel that arrives during teardown
    does not turn a preempt or an abort into ``canceled``.
    """
    result.success = outcome is GoalOutcome.SUCCESS
    result.message = reason
    if rclpy.ok():
        method = {GoalOutcome.SUCCESS: "succeed", GoalOutcome.CANCEL: "canceled"}.get(
            outcome, "abort"
        )
        getattr(goal, method)()
    return result


def every(
    period_s: float, now_s: Callable[[], float], action: Callable[[], None]
) -> Callable[[], None]:
    """``action``, at most once per ``period_s`` on ``now_s``."""
    next_s = -math.inf

    def tick() -> None:
        nonlocal next_s
        now = now_s()
        if now >= next_s:
            action()
            next_s = now + period_s

    return tick


class GoalServerBase(Node):
    """Operator latch, one active goal, and the run loop. Vehicle work is in the hooks.

    A subclass sets ``battery`` (its own vehicle's) in its constructor. While that battery
    is under ``battery_low_fraction``, the health tick calls the other vehicle's
    ``low_power`` service and then this server's own. ``~/low_power`` aborts the running
    goal, or runs the ``low_power`` hook when idle; a held operator latch refuses it.
    """

    battery: BatteryMonitor

    def __init__(self, node_name: str, latch_topic: str, peer_low_power: str) -> None:
        """Subscribe to this vehicle's operator control latch and serve ``~/low_power``.

        Only the operator asserts the latch. It defaults to clear. ``peer_low_power`` is the
        other vehicle's ``low_power`` service.
        """
        super().__init__(node_name)
        self._lock = threading.Lock()
        self._busy = False
        self._goal_name = ""
        self._latch = False
        self._low_power_requested = False
        self.callback_group = ReentrantCallbackGroup()
        # Entities that omit a group join this one, so they are not stuck behind
        # the execute callback on the node's mutually exclusive default.
        self._default_callback_group = self.callback_group
        self.create_subscription(
            Bool, latch_topic, self._on_latch, LATCHED, callback_group=self.callback_group
        )
        # Required, in [0, 1]. Reading it unset raises ParameterUninitializedException, so a
        # missing value stops the node here at startup.
        self.declare_parameter(
            "battery_low_fraction",
            Parameter.Type.DOUBLE,
            ParameterDescriptor(
                floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0)]
            ),
        )
        self.get_parameter("battery_low_fraction")
        self._peer_low_power = self.create_client(
            Trigger, peer_low_power, callback_group=self.callback_group
        )
        self.create_service(
            Trigger, "~/low_power", self._on_low_power, callback_group=self.callback_group
        )
        self._diagnostics = DiagnosticsPublisher(self)
        self._health_timer = self.create_timer(
            1.0, self._on_health_timer, callback_group=self.callback_group
        )
        self.get_logger().info(f"operator latch {latch_topic}")

    # Hooks. The defaults do nothing.

    def on_health_tick(self) -> None:
        """Runs once a second before the diagnostics publish."""

    def on_admit(self) -> None:
        """Runs once a goal is accepted."""

    def on_latch_changed(self, held: bool) -> None:
        """Runs after the operator latch changes."""

    def vehicle_lost(self) -> str | None:
        """Reason the vehicle left the mode this goal requires, or None."""
        return None

    def vehicle_connected(self) -> bool:
        """This vehicle's MAVROS link."""
        return False

    def goal_phase(self) -> str:
        """Current goal phase, or idle when no phase is active."""
        return "idle"

    def step_period_s(self) -> float:
        """Run-loop period."""
        return 0.05

    def health_status(self) -> tuple[bytes, str, dict[str, object]]:
        """Level, message, and values for this server's ``/diagnostics`` status.

        ``connected``, ``goal_status``, and ``goal_phase`` are this vehicle's state.
        ``goal_status`` is the active goal's name, or ``idle``.
        """
        busy = self.is_busy()
        values: dict[str, object] = {
            "connected": self.vehicle_connected(),
            "goal_status": self.goal_name(),
            "goal_phase": self.goal_phase(),
            "latch": self.operator_latch(),
        }
        if self.battery_low():
            return DiagnosticStatus.ERROR, "battery low", values
        if busy and not self.vehicle_connected():
            return DiagnosticStatus.ERROR, "mavros disconnected", values
        if self.operator_latch():
            return DiagnosticStatus.WARN, "operator latch", values
        if busy:
            return DiagnosticStatus.OK, "goal running", values
        return DiagnosticStatus.OK, "idle", values

    def low_power(self, res: Trigger.Response) -> Trigger.Response:
        """Low-power response with no goal running. The default does nothing."""
        res.success, res.message = True, "idle"
        return res

    # Battery and low power.

    def battery_low(self) -> bool:
        """This vehicle's battery is under ``battery_low_fraction``. Unknown is not low."""
        pct = self.battery.percentage()
        limit = float(self.get_parameter("battery_low_fraction").value)
        return pct is not None and battery_is_low(pct, limit)

    def is_low_power_requested(self) -> bool:
        """True after ``~/low_power`` asked the running goal to stop."""
        with self._lock:
            return self._low_power_requested

    def request_low_power(self) -> bool:
        """Ask the running goal to stop for low power. False when the slot is free."""
        with self._lock:
            if not self._busy:
                return False
            self._low_power_requested = True
            return True

    # Slot and latch.

    def operator_latch(self) -> bool:
        """True while the operator holds this vehicle's control latch."""
        with self._lock:
            return self._latch

    def is_busy(self) -> bool:
        """True while a goal holds the single slot."""
        with self._lock:
            return self._busy

    def goal_name(self) -> str:
        """The active goal's name, or ``idle`` when the slot is free."""
        with self._lock:
            return self._goal_name if self._busy else "idle"

    def release(self) -> None:
        """Drop the slot when execute rejects the goal before ``run``."""
        with self._lock:
            self._busy = False
            self._goal_name = ""
            self._low_power_requested = False

    def respond(self, valid: bool, why: str = "", goal: str = "") -> GoalResponse:
        """Accept one goal, or reject it. An accept claims the single slot.

        ``goal`` is the name published as ``goal_status`` while the slot is held.
        """
        with self._lock:
            error = admission_error(latch=self._latch, busy=self._busy, valid=valid, why=why)
            if error is None:
                self._busy = True
                self._goal_name = goal
        if error is not None:
            # Separate lines: rclpy records severity per call site and rejects a change.
            message = f"goal rejected: {error}"
            if valid:
                self.get_logger().info(message)
            else:
                self.get_logger().error(message)
            return GoalResponse.REJECT
        self.on_admit()
        return GoalResponse.ACCEPT

    # Stop guards and the run loop.

    def stop_guards(self) -> list[Callable[[object], GoalStopReason | None]]:
        """Priority-ordered stop checks. Earlier entries win. Subclasses extend the list."""
        return [
            lambda _: (
                GoalStopReason(GoalOutcome.PREEMPT, "operator latch")
                if self.operator_latch()
                else None
            ),
            lambda goal: (
                GoalStopReason(GoalOutcome.CANCEL, "canceled") if goal.is_cancel_requested else None
            ),
            lambda _: (
                GoalStopReason(GoalOutcome.ABORT, "low power")
                if self.is_low_power_requested()
                else None
            ),
            lambda _: (
                GoalStopReason(GoalOutcome.ABORT, lost) if (lost := self.vehicle_lost()) else None
            ),
        ]

    def poll(self, goal: object) -> GoalStopReason | None:
        """First stop guard that fires, or None to keep stepping."""
        for guard in self.stop_guards():
            stop = guard(goal)
            if stop is not None:
                return stop
        return None

    def run(
        self,
        goal: object,
        *,
        startup: Callable[[object], GoalStopReason | None],
        step: Callable[[], Step],
        teardown: Callable[[GoalOutcome, str], str],
        feedback: Callable[[object, Step], None],
    ) -> GoalStopReason:
        """Startup, the run loop, then teardown. The returned stop is the result."""
        try:
            stop = startup(goal)
            if stop is None:
                stop = self._loop(goal, step, feedback)
        except Exception as exc:
            self.get_logger().error(f"goal failed: {exc}")
            stop = GoalStopReason(GoalOutcome.ABORT, str(exc))
        try:
            stop = GoalStopReason(stop.outcome, teardown(stop.outcome, stop.reason))
        except Exception as exc:
            self.get_logger().error(f"teardown failed: {exc}")
            stop = GoalStopReason(GoalOutcome.ABORT, f"{stop.reason}; teardown failed: {exc}")
        self.release()
        return stop

    def wait_for(
        self,
        goal: object,
        done: Callable[[], bool],
        *,
        timeout_s: float,
        fail_reason: str,
        period_s: float | None = None,
        give_up: Callable[[], bool] | None = None,
        tick: Callable[[], None] | None = None,
        on_wait: Callable[[], None] | None = None,
    ) -> GoalStopReason | None:
        """Sleep on the node clock until ``done``, a stop guard, ``give_up``, or the timeout.

        ``tick`` and ``on_wait`` run once per unfinished pass. ``period_s``
        defaults to ``step_period_s`` on every pass.
        """
        end = self.now_s() + timeout_s
        while rclpy.ok():
            stop = self.poll(goal)
            if stop is not None:
                return stop
            if done():
                return None
            if self.now_s() > end or (give_up is not None and give_up()):
                return GoalStopReason(GoalOutcome.ABORT, fail_reason)
            if tick is not None:
                tick()
            if on_wait is not None:
                on_wait()
            self.sleep(self.step_period_s() if period_s is None else period_s)
        return GoalStopReason(GoalOutcome.ABORT, "shutdown")

    def sleep(self, seconds: float) -> None:
        """Block on the node clock. The thread is descheduled for the wait."""
        self.get_clock().sleep_for(Duration(seconds=max(0.0, seconds)))

    def now_s(self) -> float:
        """Node clock in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def destroy_node(self) -> bool:
        """Stop the health timer, then destroy the node."""
        timer = self._health_timer
        self._health_timer = None
        if timer is not None:
            timer.cancel()
        return super().destroy_node()

    def _loop(
        self,
        goal: object,
        step: Callable[[], Step],
        feedback: Callable[[object, Step], None],
    ) -> GoalStopReason:
        while rclpy.ok():
            stop = self.poll(goal)
            if stop is not None:
                return stop
            sample = step()
            feedback(goal, sample)
            if sample.done:
                return GoalStopReason(GoalOutcome.SUCCESS, "complete")
            self.sleep(self.step_period_s())
        return GoalStopReason(GoalOutcome.ABORT, "shutdown")

    def _on_health_timer(self) -> None:
        if not rclpy.ok():
            return
        try:
            if self.battery_low():
                self.get_logger().error("battery low: low power on both vehicles")
                if self._peer_low_power.service_is_ready():
                    self._peer_low_power.call_async(Trigger.Request())
                self._on_low_power(Trigger.Request(), Trigger.Response())
            self.on_health_tick()
            level, message, values = self.health_status()
            self._diagnostics.publish([self._diagnostics.status("goal", level, message, **values)])
        except RuntimeError as exc:
            # A tick that overlaps destroy_node uses an entity whose destruction
            # was already requested. That is shutdown, not a health failure.
            if "destruction was requested" not in str(exc):
                raise

    def _on_low_power(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        """Stop the running goal, or run the idle response. Refused while latched."""
        if self.operator_latch():
            res.success, res.message = False, "operator latch"
            return res
        if self.request_low_power():
            res.success, res.message = True, "low power requested"
            return res
        return self.low_power(res)

    def _on_latch(self, msg: Bool) -> None:
        held = bool(msg.data)
        with self._lock:
            changed = held != self._latch
            self._latch = held
        if changed:
            self.get_logger().info("operator latch asserted" if held else "operator latch cleared")
            self.on_latch_changed(held)
