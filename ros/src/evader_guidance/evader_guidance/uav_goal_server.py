#!/usr/bin/env python
"""Quad goal server: one Ros2UavControllerBase goal at a time.

Startup waits for MAVROS and a local pose, activates the beacon detector, then
sets GUIDED, arms, and takes off. Each registered ``Ros2UavControllerBase`` owns
its action contract, parameters, setpoint computation, and post-goal hold pose.
Teardown lands for a low-power request (``~/low_power``, or ``~/land``), with no setpoint.
A canceled or finished goal leaves an airborne GUIDED quad in a pose hold at the
goal's altitude: one pose, then nothing. An operator-latch preempt publishes idle
and deactivates the detector. Idle publishes no setpoint.
"""

from __future__ import annotations

import math
import signal
import threading
import time
from collections.abc import Callable
from typing import Any

import rclpy
from evader_description.node import VehicleDescription
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from evader_guidance.flight_phase import FlightPhaseReport
from evader_guidance.goal_server_base import GoalOutcome, GoalStopReason, Step, finish_action
from evader_guidance.goal_server_base import GoalServerBase as _Base
from evader_guidance.track_watch import TrackWatch
from evader_guidance.uav_controller import (
    TAKEOFF_CLEARANCE_M,
    FollowController,
    HoverController,
    Ros2UavControllerBase,
)
from evader_interfaces.action import FollowRover
from evader_interfaces.msg import FlightPhase
from evader_ros.lifecycle import ManagedNodes
from evader_ros.mavros import UavMavrosClient

MANAGED = ("/uav/beacon_detector",)
SHUTDOWN_LAND_S = 45.0
__all__ = ["MANAGED", "SHUTDOWN_LAND_S", "TAKEOFF_CLEARANCE_M", "UavGoalServer", "land_on_exit"]


def land_on_exit(reason: str, armed: bool, mode: str) -> bool:
    """Land for a low-power request while armed in GUIDED.

    A finished or canceled goal leaves an airborne quad hovering. Arrival at the
    hover point is not a land condition.
    """
    if not armed or mode != "GUIDED":
        return False
    return reason == "low power"


def _rate_error(value: object) -> str | None:
    """Why ``value`` is not a usable ``setpoint_rate_hz``, or None."""
    try:
        rate = float(value)  # type: ignore[arg-type]
    except (ValueError, TypeError) as exc:
        return str(exc)
    if not math.isfinite(rate) or rate <= 0.0:
        return "setpoint_rate_hz must be finite and positive"
    return None


def _wall_wait(busy: Callable[[], bool], end: float) -> None:
    """Sleep on the wall clock while ``busy``, until ``end`` or shutdown."""
    while busy() and time.monotonic() < end and rclpy.ok():
        time.sleep(0.2)


class UavGoalServer(_Base):
    """MAVROS server for one ``Ros2UavControllerBase`` goal at a time."""

    def __init__(self) -> None:
        """Declare parameters and connect MAVROS, lifecycle, and registered controllers."""
        super().__init__(
            "uav_goal_server", "/operator/uav_control_latch", "/ugv/goal_server/low_power"
        )
        self._declare()
        robot = str(self.declare_parameter("robot", "").value)
        camera_info_topic = str(
            self.declare_parameter("camera_info_topic", "/uav/bore_ir/camera_info").value
        )
        self.description = (
            VehicleDescription(
                self,
                robot,
                models=("camera",),
                camera_info_topic=camera_info_topic,
            )
            if robot
            else None
        )
        cb = self.callback_group
        ns = str(self.get_parameter("mavros_ns").value)
        self.uav = UavMavrosClient(
            self,
            ns,
            float(self.get_parameter("arm_timeout_s").value),
            float(self.get_parameter("mode_timeout_s").value),
            pose_rate_hz=float(self.get_parameter("pose_rate_hz").value),
            callback_group=cb,
        )
        self.battery = self.uav.battery
        self._managed = ManagedNodes(self, MANAGED, cb)
        self.phases = FlightPhaseReport(self, "/uav/flight_phase")
        self.track = TrackWatch(self, cb)
        # The operator's Land: the same handler as ~/low_power.
        self.create_service(Trigger, "~/land", self._on_low_power, callback_group=cb)
        hooks = {
            "set_phase": self.phases.publish,
            "now_s": self.now_s,
            "log_phase": self.phases.log,
        }
        self.hover = HoverController(self, self.uav, cb, **hooks)
        self.follow = FollowController(self, self.uav, cb, **hooks)
        self._controllers: tuple[Ros2UavControllerBase, ...] = (self.hover, self.follow)
        for ctrl in self._controllers:
            ctrl.declare_parameters()
        self._last_goal_height_m = float(self.get_parameter("follow.height_m").value)
        self._airborne = False
        self._active: Ros2UavControllerBase | None = None
        self._climb_m = 0.0
        self._next_cmd = 0.0
        self._shutting_down = False
        self._landing = threading.Lock()
        self.add_on_set_parameters_callback(self._on_parameters)
        for ctrl in self._controllers:
            ActionServer(
                self,
                ctrl.action_type,
                ctrl.action_name,
                execute_callback=lambda goal, c=ctrl: self._execute(c, goal),
                goal_callback=lambda req, c=ctrl: self._on_goal(c, req),
                cancel_callback=lambda _goal: CancelResponse.ACCEPT,
                callback_group=cb,
            )
        self.get_logger().info(f"mavros_ns={ns} managed={list(MANAGED)}")

    # Hooks.

    def on_latch_changed(self, held: bool) -> None:
        """A latch asserted with no goal running ends the hold, as a preempt does."""
        if not held or self.is_busy() or self.phases.phase in ("", "idle"):
            return
        self._go_idle()

    def vehicle_lost(self) -> str | None:
        """The quad left GUIDED or disarmed after it was airborne."""
        if not self._airborne or self.uav.is_guided_armed():
            return None
        return "quad left GUIDED or disarmed"

    def vehicle_connected(self) -> bool:
        """The quad MAVROS link."""
        return self.uav.is_connected()

    def goal_phase(self) -> str:
        """CONNECT, ARM, TAKEOFF, GOTO, HOLD, FOLLOW, or idle."""
        return self.phases.phase or "idle"

    def health_status(self) -> tuple[bytes, str, dict[str, object]]:
        """Quad mode and arming on top of connection, goal status, and goal phase."""
        level, message, values = super().health_status()
        values["mode"] = self.uav.mode()
        values["armed"] = self.uav.is_armed()
        values["airborne"] = self._airborne
        return level, message, values

    def step_period_s(self) -> float:
        """Match the setpoint rate so feedback and phase updates stay together."""
        return 1.0 / float(self.get_parameter("setpoint_rate_hz").value)

    def shutdown_land(self) -> None:
        """Refuse new goals and wait for the normal land path to disarm before exiting."""
        with self._lock:
            if self._shutting_down:
                return
            self._shutting_down = True
        if not self.uav.is_connected():
            self.get_logger().warning("shutdown: mavros disconnected; land skipped")
            return
        try:
            end = time.monotonic() + SHUTDOWN_LAND_S
            if self.request_low_power():
                _wall_wait(self.is_busy, end)
                return
            if not self.uav.is_guided_armed():
                return
            if self._land_exclusive(timeout_s=SHUTDOWN_LAND_S) is None:
                _wall_wait(self._landing.locked, end)
        except Exception as exc:
            self.get_logger().error(f"shutdown land failed: {exc}")

    # Setup and callbacks.

    def _declare(self) -> None:
        self.declare_parameter("mavros_ns", "/uav/mavros")
        self.declare_parameter("pose_rate_hz", 50.0)
        self.declare_parameter("setpoint_rate_hz", 10.0)
        self.declare_parameter("arm_timeout_s", 300.0)
        self.declare_parameter("mode_timeout_s", 10.0)
        self.declare_parameter("phase_timeout_s", 120.0)
        why = _rate_error(self.get_parameter("setpoint_rate_hz").value)
        if why:
            raise ValueError(why)

    def _on_parameters(self, params: list[Parameter]) -> SetParametersResult:
        """Check setpoint_rate_hz and delegate controller parameter updates."""
        for p in params:
            if p.name == "setpoint_rate_hz" and (why := _rate_error(p.value)):
                return SetParametersResult(successful=False, reason=why)
        for ctrl in self._controllers:
            res = ctrl.on_parameters(params)
            if not res.successful:
                return res
        return SetParametersResult(successful=True)

    def low_power(self, res: Trigger.Response) -> Trigger.Response:
        """With no goal running: land when armed or airborne."""
        pose = self.uav.pose()
        at_alt = self.uav.in_air() or (pose is not None and pose.pose.position.z >= 0.5)
        if not self.uav.is_armed() and not at_alt:
            res.success, res.message = True, "already on ground"
            return res
        ok = self._land_exclusive()
        if ok is None:
            res.success, res.message = True, "already landing"
            return res
        res.success = ok
        res.message = "LAND: disarmed" if ok else "LAND: timeout"
        return res

    # Goal stages.

    def _on_goal(self, ctrl: Ros2UavControllerBase, request: Any) -> GoalResponse:
        with self._lock:
            shutting_down = self._shutting_down
        if shutting_down:
            return self.respond(False, "shutting down", goal=ctrl.goal_name)
        why = ctrl.validate(request)
        return self.respond(why is None, why or "", goal=ctrl.goal_name)

    def _execute(self, ctrl: Ros2UavControllerBase, goal: Any) -> Any:
        self._active = ctrl
        self._climb_m = ctrl.arm(goal.request, default_height_m=self._last_goal_height_m)
        self._last_goal_height_m = ctrl.goal_height_m
        stop = self.run(
            goal,
            startup=self._startup,
            step=lambda: ctrl.step(goal),
            teardown=self._teardown,
            feedback=self._feedback,
        )
        return finish_action(goal, ctrl.action_type.Result(), stop.outcome, stop.reason)

    def _startup(self, goal: Any) -> GoalStopReason | None:
        self._airborne = False
        self.phases.reset_log()
        limit = float(self.get_parameter("phase_timeout_s").value)
        stop = self._wait_phase(goal, "CONNECT", self.uav.is_connected, limit)
        if stop:
            return stop
        if not self.uav.request_pose_rates(float(self.get_parameter("pose_rate_hz").value)):
            self.get_logger().warning("local-position message rate was not accepted")
        stop = self._wait_phase(goal, "CONNECT", self.uav.pose_ready, limit)
        if stop:
            return stop
        self.phases.idle()
        failed = self._managed.up()
        if failed:
            return GoalStopReason(GoalOutcome.ABORT, failed)
        self._next_cmd = 0.0
        stop = self._wait_phase(
            goal, "ARM", self.uav.is_guided_armed, self.uav.arm_timeout_s, tick=self._poke_guided
        )
        if stop:
            return stop
        if not (self.uav.is_guided_armed() and self.uav.in_air()):
            if not self.uav.takeoff(self._climb_m):
                return GoalStopReason(GoalOutcome.ABORT, "TAKEOFF: rejected")
            stop = self._wait_phase(goal, "TAKEOFF", self.uav.in_air, limit, self._distance)
            if stop:
                return stop
        self._airborne = True
        assert self._active is not None
        self._active.begin_run(self.now_s())
        self.phases.log(self._active.run_phase)
        return None

    def _teardown(self, outcome: GoalOutcome, reason: str) -> str:
        ctrl = self._active
        land = land_on_exit(reason, self.uav.is_armed(), self.uav.mode())
        hold = (
            not land
            and outcome is not GoalOutcome.PREEMPT
            and self._airborne
            and self.uav.is_guided_armed()
        )
        if hold:
            self._hold_once()
        if ctrl is not None:
            ctrl.disarm()
        self._active = None
        if land:
            return reason + ("; landed" if self._land_now() else "; land timeout")
        if not hold:
            self._go_idle()
        return reason

    def _feedback(self, goal: Any, sample: Step) -> None:
        fb = (self._active or self.hover).make_feedback(sample)
        lost, state = self.track.snapshot()
        fb.track_lost = lost
        if isinstance(fb, FollowRover.Feedback):
            fb.track_state = state
        goal.publish_feedback(fb)

    # Helpers.

    def _wait_phase(
        self,
        goal: Any,
        phase: str,
        pred: Callable[[], bool],
        timeout_s: float,
        dist: Callable[[], float] | None = None,
        tick: Callable[[], None] | None = None,
    ) -> GoalStopReason | None:
        """Log ``phase`` and wait for ``pred`` with phase feedback on every pass."""
        self.phases.log(phase)
        return self.wait_for(
            goal,
            pred,
            timeout_s=timeout_s,
            fail_reason=f"{phase}: timeout after {timeout_s:.0f} s",
            tick=tick,
            on_wait=lambda: self._feedback(
                goal, Step(phase=phase, distance_m=dist() if dist else math.nan)
            ),
        )

    def _poke_guided(self) -> None:
        """One GUIDED or arm request, with a gap so the autopilot is not flooded."""
        now = self.now_s()
        if now < self._next_cmd:
            return
        if self.uav.mode() != "GUIDED":
            self._next_cmd = now + 0.5
            self.uav.command_mode("GUIDED")
        elif not self.uav.is_armed():
            self._next_cmd = now + 2.0
            self.uav.command_arm(True)

    def _hold_once(self) -> None:
        """HOLD telemetry and at most one pose from the active controller."""
        if self._active is not None:
            hold, already_held = self._active.hold_pose()
        else:
            hold, already_held = self.uav.pose(), False
        self.phases.publish(FlightPhase.POSE, phase="HOLD", target=hold)
        if hold is not None and not already_held:
            self.uav.send_pose(hold)

    def _go_idle(self) -> None:
        """Publish idle, deactivate managed nodes, and mark the quad not airborne."""
        self.phases.idle()
        self._managed.down()
        self._airborne = False

    def _land_exclusive(self, timeout_s: float | None = None) -> bool | None:
        """Land unless another land is running. None when one is."""
        if not self._landing.acquire(blocking=False):
            return None
        try:
            return self._land_now(timeout_s)
        finally:
            self._landing.release()

    def _land_now(self, timeout_s: float | None = None) -> bool:
        """Publish the LAND phase, command LAND, confirm disarm, then go idle."""
        self.phases.publish(FlightPhase.IDLE, phase="LAND")
        self.phases.log("LAND")
        ok = self.uav.land() and self._wait_disarm(timeout_s=timeout_s)
        self._go_idle()
        return ok

    def _wait_disarm(self, timeout_s: float | None = None) -> bool:
        limit = (
            float(self.get_parameter("phase_timeout_s").value)
            if timeout_s is None
            else float(timeout_s)
        )
        end = self.now_s() + limit
        while rclpy.ok() and self.now_s() < end:
            if not self.uav.is_armed():
                return True
            self.sleep(0.5)
        return not self.uav.is_armed()

    def _distance(self) -> float:
        return self._active.distance_m() if self._active is not None else math.nan


def main() -> None:
    """Run the goal server. A signal lands the quad when it is still armed in GUIDED."""
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = UavGoalServer()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    landing = threading.Event()

    def _land_then_stop() -> None:
        node.shutdown_land()
        rclpy.try_shutdown()

    def _on_signal(_signum: int, _frame: object) -> None:
        if not landing.is_set():
            landing.set()
            threading.Thread(target=_land_then_stop, name="land_on_shutdown", daemon=True).start()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown_land()
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
