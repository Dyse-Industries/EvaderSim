"""ROS shell for a goal core: operator latch, low power, health, and the node clock.

The goal core owns the slot, the latch and the goal phase. This node reads the
vehicle, calls the core under ``self._lock``, and applies the returned effects
after releasing it. The execute loop sleeps on the node clock. That wait does not
spin. Callbacks share one reentrant group on a ``MultiThreadedExecutor``, so the
operator latch or a cancel is handled on another thread while the loop is asleep.
Only the operator asserts that latch.
"""

from __future__ import annotations

import threading
from typing import Any

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from evader_interfaces.srv import CancelGoal
from evader_py.guidance.goal_core import (
    ActionStep,
    Effect,
    FinishGoal,
    GoalAuthority,
    GoalOutcome,
    GoalStopReason,
    UavGoalCore,
    UgvGoalCore,
    admission_error,
    parse_authority,
)
from evader_ros.diagnostics import DiagnosticsPublisher
from evader_ros.mavros import BatteryMonitor, battery_is_low
from evader_ros.qos import LATCHED

__all__ = [
    "ActionStep",
    "GoalAuthority",
    "GoalOutcome",
    "GoalServerBase",
    "GoalStopReason",
    "admission_error",
    "finish_action",
    "parse_authority",
]


def finish_action(goal: Any, result: Any, outcome: GoalOutcome, reason: str) -> Any:
    """Write the result and move the goal handle to the matching terminal state.

    The outcome decides the transition. A cancel that arrives during teardown
    does not turn a preempt or an abort into ``canceled``. A cross-client
    ``~/cancel`` leaves the action handle in ``EXECUTING`` (not ``CANCELING``),
    where ``rcl_action`` only allows ``abort`` for a non-success terminal state.
    """
    result.success = outcome is GoalOutcome.SUCCESS
    result.message = reason
    if rclpy.ok():
        if outcome is GoalOutcome.SUCCESS:
            goal.succeed()
        elif outcome is GoalOutcome.CANCEL and goal.is_cancel_requested:
            goal.canceled()
        else:
            goal.abort()
    return result


class GoalServerBase(Node):
    """Latch subscription, ``~/low_power``, health diagnostics, and the node clock.

    A subclass sets ``battery`` (its own vehicle's) and ``_core`` in its constructor,
    and defines ``_snapshot`` and ``_apply_effects``. While that battery is under
    ``battery_low_fraction``, the health tick calls the other vehicle's ``low_power``
    service and then this server's own.
    """

    battery: BatteryMonitor
    _core: UgvGoalCore | UavGoalCore

    def __init__(
        self, node_name: str, latch_topic: str, peer_low_power: str, **node_kwargs: object
    ) -> None:
        """Subscribe to this vehicle's operator control latch and serve ``~/low_power``.

        Only the operator asserts the latch. It defaults to clear. ``peer_low_power`` is the
        other vehicle's ``low_power`` service.
        """
        super().__init__(node_name, **node_kwargs)
        self._lock = threading.Lock()
        self._slot_cv = threading.Condition(self._lock)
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
        self.create_service(
            CancelGoal, "~/cancel", self._on_cancel_service, callback_group=self.callback_group
        )
        self._diagnostics = DiagnosticsPublisher(self)
        self._health_timer = self.create_timer(
            1.0, self._on_health_timer, callback_group=self.callback_group
        )
        self.get_logger().info(f"operator latch {latch_topic}")

    # Subclass hooks.

    def on_health_tick(self) -> None:
        """Runs once a second before the diagnostics publish. The default does nothing."""

    def vehicle_connected(self) -> bool:
        """This vehicle's MAVROS link."""
        return False

    def goal_phase(self) -> str:
        """Current goal phase, or idle when no phase is active."""
        return "idle"

    def step_period_s(self) -> float:
        """Run-loop period."""
        return 0.05

    def _snapshot(self) -> Any:
        """The vehicle state the core reads."""
        raise NotImplementedError

    def _apply_effects(self, effects: list[Effect]) -> FinishGoal | None:
        """Perform the core's effects outside ``self._lock``."""
        raise NotImplementedError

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
            "authority": self.goal_authority(),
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

    # Core state, read and changed under the lock.

    def battery_low(self) -> bool:
        """This vehicle's battery is under ``battery_low_fraction``. Unknown is not low."""
        pct = self.battery.percentage()
        limit = float(self.get_parameter("battery_low_fraction").value)
        return pct is not None and battery_is_low(pct, limit)

    def is_busy(self) -> bool:
        """True while a goal holds the single slot."""
        with self._lock:
            return self._core.busy

    def operator_latch(self) -> bool:
        """True while the operator holds this vehicle's control latch."""
        with self._lock:
            return self._core.latch

    def goal_name(self) -> str:
        """The active goal's name, or ``idle`` when the slot is free."""
        with self._lock:
            return self._core.goal_name

    def goal_authority(self) -> str:
        """The active goal's authority name, or ``none`` when idle."""
        with self._lock:
            auth = self._core.authority
            return auth.name if auth is not None else "none"

    def release(self) -> None:
        """Free the slot (or hand it to a pending preempting goal) and wake waiters."""
        with self._slot_cv:
            self._core.release()
            self._slot_cv.notify_all()

    def notify_slot(self) -> None:
        """Wake any preempting execute thread waiting for slot handoff."""
        with self._slot_cv:
            self._slot_cv.notify_all()

    def wait_handoff(self, timeout_s: float = 10.0) -> bool:
        """Wait until a preempted goal finishes releasing the slot."""
        with self._slot_cv:
            return self._slot_cv.wait_for(
                lambda: not self._core.preempt_pending or not rclpy.ok(),
                timeout=timeout_s,
            )

    def request_low_power(self) -> bool:
        """Ask the running goal to stop for low power. False when the slot is free."""
        with self._lock:
            return self._core.request_low_power()

    def is_low_power_requested(self) -> bool:
        """True after ``~/low_power`` asked the running goal to stop."""
        with self._lock:
            return self._core.low_power_requested

    # Node clock.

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

    # Callbacks.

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
        """Stop the running goal, or run the core's idle response. Refused while latched."""
        snap = self._snapshot()
        with self._lock:
            res.success, res.message, effects = self._core.on_low_power(snap)
        self._apply_effects(effects)
        return res

    def _on_cancel_service(
        self, req: CancelGoal.Request, res: CancelGoal.Response
    ) -> CancelGoal.Response:
        """Cancel the active goal if ``req.authority`` outranks or matches it."""
        try:
            authority = parse_authority(req.authority)
        except ValueError as exc:
            res.success = False
            res.message = str(exc)
            return res
        with self._lock:
            res.success, res.message = self._core.on_cancel(authority)
        return res

    def _on_latch(self, msg: Bool) -> None:
        snap = self._snapshot()
        with self._lock:
            effects = self._core.on_latch(bool(msg.data), snap)
        self._apply_effects(effects)
