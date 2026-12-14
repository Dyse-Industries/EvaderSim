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
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.action import GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from evader_guidance.mavros_core import VehicleMavrosClient

_LATCH_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# mavros_node sets the UAS url to /uas{tgt_system} and the diagnostic hardware
# id to uas:// plus that url. The quad is system 1, the rover is system 2
# (config/mavros/uav.yaml, ugv.yaml).
_UAS_HARDWARE_ID = {"uav": "uas:///uas1", "ugv": "uas:///uas2"}


def diagnostic_hardware_id(namespace: str, node_name: str = "") -> str:
    """MAVROS UAS hardware id for this vehicle. ``none`` when it is not one."""
    vehicle = namespace.strip("/").split("/")[0]
    if vehicle in _UAS_HARDWARE_ID:
        return _UAS_HARDWARE_ID[vehicle]
    for key, hwid in _UAS_HARDWARE_ID.items():
        if node_name == key or node_name.startswith(f"{key}_"):
            return hwid
    return "none"


def diagnostic_status_name(fqn: str, task: str) -> str:
    """``diagnostic_updater`` status name: ``<fully qualified node>: <task>``."""
    return f"{fqn}: {task}"


class Outcome(Enum):
    """How a goal ended."""

    SUCCESS = "success"
    CANCEL = "cancel"
    ABORT = "abort"
    PREEMPT = "preempt"


@dataclass(frozen=True)
class Stop:
    """Why a goal is leaving its current stage."""

    outcome: Outcome
    reason: str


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


def finish_action(goal: Any, result: Any, outcome: Outcome, reason: str) -> Any:
    """Write the result and move the goal handle to the matching terminal state.

    The outcome decides the transition. A cancel that arrives during teardown
    does not turn a preempt or an abort into ``canceled``.
    """
    result.success = outcome is Outcome.SUCCESS
    result.message = reason
    if rclpy.ok():
        method = {Outcome.SUCCESS: "succeed", Outcome.CANCEL: "canceled"}.get(outcome, "abort")
        getattr(goal, method)()
    return result


@dataclass
class Step:
    """One run-loop sample."""

    done: bool = False
    phase: str = ""
    distance_m: float = math.nan


class GoalServerBase(Node):
    """Operator latch, one active goal, and the run loop. Vehicle work is in the hooks."""

    def __init__(self, node_name: str, latch_topic: str) -> None:
        """Subscribe to this vehicle's operator control latch.

        Only the operator asserts it. The latch defaults to clear.
        """
        super().__init__(node_name)
        self._lock = threading.Lock()
        self._busy = False
        self._goal_name = ""
        self._latch = False
        self._batteries: list[tuple[str, VehicleMavrosClient]] = []
        self.callback_group = ReentrantCallbackGroup()
        # Entities that omit a group join this one, so they are not stuck behind
        # the execute callback on the node's mutually exclusive default.
        self._default_callback_group = self.callback_group
        self.create_subscription(
            Bool,
            latch_topic,
            self._on_latch,
            _LATCH_QOS,
            callback_group=self.callback_group,
        )
        self._diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self._health_timer = self.create_timer(
            1.0, self._on_health_timer, callback_group=self.callback_group
        )
        self.get_logger().info(f"operator latch {latch_topic}")

    def on_health_tick(self) -> None:
        """One-second hook. The quad server lands here when the battery is low and no goal is running."""

    def vehicle_connected(self) -> bool:
        """This vehicle's MAVROS link. Subclasses override."""
        return False

    def goal_phase(self) -> str:
        """Current goal phase, or idle when no phase is active."""
        return "idle"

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
        battery = self.battery_which()
        if battery:
            return DiagnosticStatus.ERROR, f"battery low: {battery}", values
        if busy and not self.vehicle_connected():
            return DiagnosticStatus.ERROR, "mavros disconnected", values
        if self.operator_latch():
            return DiagnosticStatus.WARN, "operator latch", values
        if busy:
            return DiagnosticStatus.OK, "goal running", values
        return DiagnosticStatus.OK, "idle", values

    def destroy_node(self) -> bool:
        """Stop the health timer, then destroy the node."""
        timer = self._health_timer
        self._health_timer = None
        if timer is not None:
            timer.cancel()
        return super().destroy_node()

    def _on_health_timer(self) -> None:
        if not rclpy.ok():
            return
        try:
            self.on_health_tick()
            self._publish_diagnostics()
        except RuntimeError as exc:
            # A tick that overlaps destroy_node uses an entity whose destruction
            # was already requested. That is shutdown, not a health failure.
            if "destruction was requested" not in str(exc):
                raise

    def _publish_diagnostics(self) -> None:
        level, message, values = self.health_status()
        status = DiagnosticStatus()
        # These constants are one-byte values. int() rejects them.
        status.level = level if isinstance(level, (bytes, bytearray)) else bytes([int(level)])
        status.name = diagnostic_status_name(self.get_fully_qualified_name(), "goal")
        status.message = message
        status.hardware_id = diagnostic_hardware_id(self.get_namespace(), self.get_name())
        status.values = [KeyValue(key=str(key), value=str(value)) for key, value in values.items()]
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self._diag_pub.publish(array)

    def on_admit(self) -> None:
        """Called once a goal is accepted. The UGV server cancels a pending disarm here."""

    def vehicle_lost(self) -> str | None:
        """Reason the vehicle left the mode this goal requires, or None."""
        return None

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

    def stop_guards(self) -> list[Callable[[object], Stop | None]]:
        """Priority-ordered stop checks. Earlier entries win. Subclasses extend the list."""
        return [
            lambda _: Stop(Outcome.PREEMPT, "operator latch") if self.operator_latch() else None,
            lambda goal: Stop(Outcome.CANCEL, "canceled") if goal.is_cancel_requested else None,
            lambda _: (
                Stop(Outcome.ABORT, f"battery low: {which}")
                if (which := self.battery_which())
                else None
            ),
            lambda _: Stop(Outcome.ABORT, lost) if (lost := self.vehicle_lost()) else None,
        ]

    def poll(self, goal: object) -> Stop | None:
        """First stop guard that fires, or None to keep stepping."""
        for guard in self.stop_guards():
            stop = guard(goal)
            if stop is not None:
                return stop
        return None

    def apply_battery_fraction(self) -> str | None:
        """Push ``battery_low_fraction`` to every battery client. A reason when it is not in (0, 1]."""
        from rclpy.exceptions import ParameterUninitializedException

        try:
            value = self.get_parameter("battery_low_fraction").value
        except ParameterUninitializedException:
            value = None
        if value is None or not math.isfinite(value) or not (0.0 < float(value) <= 1.0):
            return "battery_low_fraction must be in (0, 1]"
        for _name, client in self._batteries:
            client.set_battery_fraction(float(value))
        return None

    def on_latch_changed(self, held: bool) -> None:
        """Hook after the operator latch changes. The quad server stops an idle hover here."""

    def battery_which(self) -> str | None:
        """``uav``, ``ugv``, ``both``, or None. Unknown percentages are not low."""
        lows = [name for name, client in self._batteries if client.is_battery_low()]
        if not lows:
            return None
        if len(lows) > 1:
            return "both"
        return lows[0]

    def run(
        self,
        goal: object,
        *,
        startup: Callable[[object], Stop | None],
        step: Callable[[object], Step],
        teardown: Callable[[Outcome, str], str],
        feedback: Callable[[object, Step], None],
    ) -> Stop:
        """Startup, the run loop, then teardown. The returned stop is the result."""
        try:
            stop = startup(goal)
            if stop is None:
                stop = self._loop(goal, step, feedback)
        except Exception as exc:
            self.get_logger().error(f"goal failed: {exc}")
            stop = Stop(Outcome.ABORT, str(exc))
        try:
            stop = Stop(stop.outcome, teardown(stop.outcome, stop.reason))
        except Exception as exc:
            self.get_logger().error(f"teardown failed: {exc}")
            stop = Stop(Outcome.ABORT, f"{stop.reason}; teardown failed: {exc}")
        self.release()
        return stop

    def sleep(self, seconds: float) -> None:
        """Block on the node clock. The thread is descheduled for the wait."""
        self.get_clock().sleep_for(Duration(seconds=max(0.0, seconds)))

    def now_s(self) -> float:
        """Node clock in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def step_period_s(self) -> float:
        """Run-loop period. Subclasses override from their rate parameter."""
        return 0.05

    def _loop(
        self,
        goal: object,
        step: Callable[[object], Step],
        feedback: Callable[[object, Step], None],
    ) -> Stop:
        while rclpy.ok():
            stop = self.poll(goal)
            if stop is not None:
                return stop
            sample = step(goal)
            feedback(goal, sample)
            if sample.done:
                return Stop(Outcome.SUCCESS, "complete")
            self.sleep(self.step_period_s())
        return Stop(Outcome.ABORT, "shutdown")

    def _on_latch(self, msg: Bool) -> None:
        held = bool(msg.data)
        with self._lock:
            changed = held != self._latch
            self._latch = held
        if changed:
            self.get_logger().info("operator latch asserted" if held else "operator latch cleared")
            self.on_latch_changed(held)
