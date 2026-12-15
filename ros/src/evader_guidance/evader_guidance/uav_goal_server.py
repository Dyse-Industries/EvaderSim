#!/usr/bin/env python
"""Quad goal server: one Ros2UavControllerBase goal at a time.

Startup waits for MAVROS and a local pose, activates the beacon detector, then
sets GUIDED, arms, and takes off. Each registered ``Ros2UavControllerBase`` owns
its action contract, parameters, setpoint computation, and post-goal hold pose.
Teardown lands for a battery failsafe or an explicit land request, with no setpoint.
A canceled or finished goal leaves an airborne GUIDED quad in a pose hold at the
goal's altitude: one pose, then nothing. An operator-latch preempt publishes idle
and deactivates the detector. Idle publishes no setpoint.
"""

from __future__ import annotations

import math
import os
import signal
import threading
import time
from collections.abc import Callable
from typing import Any

import rclpy
from lifecycle_msgs.msg import State as LifeState
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from evader_guidance.goal_server_base import (
    GoalServerBase as _Base,
)
from evader_guidance.goal_server_base import Outcome, Step, Stop, finish_action
from evader_guidance.mavros_core import UavMavrosClient, VehicleMavrosClient
from evader_guidance.uav_controller import (
    TAKEOFF_CLEARANCE_M,
    FollowController,
    HoverController,
    Ros2UavControllerBase,
)
from evader_interfaces.action import FollowRover
from evader_interfaces.msg import FlightPhase, TrackStatus
from evader_msg_io import Ros2FlightPhasePub

MANAGED = ("/uav/beacon_detector",)
SHUTDOWN_LAND_S = 45.0
__all__ = ["MANAGED", "SHUTDOWN_LAND_S", "TAKEOFF_CLEARANCE_M", "UavGoalServer", "land_on_exit"]


def land_on_exit(reason: str, armed: bool, mode: str) -> bool:
    """Land for a battery failsafe or an explicit land request while armed in GUIDED.

    A finished or canceled goal leaves an airborne quad hovering. Arrival at the
    hover point is not a land condition. An operator-latch preempt deactivates
    managed nodes in ``_teardown``.
    """
    if not armed or mode != "GUIDED":
        return False
    return reason.startswith("battery low") or reason == "land requested"


class _Managed:
    """Configure, activate, and deactivate managed lifecycle nodes."""

    def __init__(self, node: _Base, call: Callable[..., Any], callback_group: Any) -> None:
        """Create get_state and change_state clients for each managed node."""
        self._node = node
        self._call = call
        cb = callback_group
        self._life = {
            name: (
                node.create_client(GetState, f"{name}/get_state", callback_group=cb),
                node.create_client(ChangeState, f"{name}/change_state", callback_group=cb),
            )
            for name in MANAGED
        }

    def up(self) -> str | None:
        """Configure then activate. The return is an error string, or None."""
        for name in MANAGED:
            if not self._transition(name, Transition.TRANSITION_CONFIGURE):
                return f"{name}: configure failed"
            self._node.get_logger().info(f"{name} configured")
            if not self._transition(name, Transition.TRANSITION_ACTIVATE):
                return f"{name}: activate failed"
            self._node.get_logger().info(f"{name} activated")
        return None

    def down(self) -> None:
        """Deactivate managed nodes in reverse order. Errors are logged."""
        for name in reversed(MANAGED):
            if self._transition(name, Transition.TRANSITION_DEACTIVATE):
                self._node.get_logger().info(f"{name} deactivated")
            else:
                self._node.get_logger().error(f"{name}: deactivate failed")

    def _transition(self, name: str, transition: int) -> bool:
        get_cli, change_cli = self._life[name]
        st = self._call(get_cli, GetState.Request())
        if st is None:
            return False
        if self._already(st.current_state.id, transition):
            return True
        req = ChangeState.Request()
        req.transition.id = transition
        resp = self._call(change_cli, req)
        return bool(resp and resp.success)

    def _already(self, sid: int, transition: int) -> bool:
        inactive = LifeState.PRIMARY_STATE_INACTIVE
        active = LifeState.PRIMARY_STATE_ACTIVE
        if transition == Transition.TRANSITION_CONFIGURE:
            return sid in (inactive, active)
        if transition == Transition.TRANSITION_ACTIVATE:
            return sid == active
        if transition == Transition.TRANSITION_DEACTIVATE:
            return sid != active
        return False


class UavGoalServer(_Base):
    """MAVROS server for one ``Ros2UavControllerBase`` goal at a time."""

    def __init__(self) -> None:
        """Declare parameters and connect MAVROS, lifecycle, and registered controllers."""
        super().__init__("uav_goal_server", "/operator/uav_control_latch")
        self._declare()
        cb = self.callback_group
        ns = str(self.get_parameter("mavros_ns").value)
        peer = str(self.get_parameter("peer_mavros_ns").value)
        arm_s = float(self.get_parameter("arm_timeout_s").value)
        mode_s = float(self.get_parameter("mode_timeout_s").value)
        pose_hz = float(self.get_parameter("pose_rate_hz").value)
        self.uav = UavMavrosClient(
            self, ns, arm_s, mode_s, None, pose_rate_hz=pose_hz, callback_group=cb
        )
        self.ugv = VehicleMavrosClient(self, peer, arm_s, mode_s, None, callback_group=cb)
        self._batteries = [("uav", self.uav), ("ugv", self.ugv)]
        self._managed = _Managed(self, self.uav._call, cb)
        self._bind_flight(cb)
        hooks = {
            "set_phase": self._set_phase,
            "now_s": lambda: self.now_s(),
            "log_phase": self._log,
        }
        self.hover = HoverController(self, self.uav, cb, **hooks)
        self.follow = FollowController(self, self.uav, cb, **hooks)
        self._controllers: tuple[Ros2UavControllerBase, ...] = (self.hover, self.follow)
        for ctrl in self._controllers:
            ctrl.declare_parameters()
        self._last_goal_height_m = float(self.get_parameter("follow.height_m").value)
        self.add_on_set_parameters_callback(self._on_parameters)
        self._bind_actions(cb)
        self._land_requested = False
        why = self.apply_battery_fraction()
        if why:
            self.get_logger().warning(f"{why}; goals are rejected until it is set")
        self.get_logger().info(f"mavros_ns={ns} managed={list(MANAGED)}")

    def is_land_requested(self) -> bool:
        """True after the land service asks the active goal to end."""
        with self._lock:
            return self._land_requested

    def request_land(self) -> bool:
        """Ask the active goal to end. False when the slot is free."""
        with self._lock:
            if not self._busy:
                return False
            self._land_requested = True
            return True

    def release(self) -> None:
        """Drop the slot and any land request with it."""
        super().release()
        with self._lock:
            self._land_requested = False

    def stop_guards(self) -> list[Callable[[object], Stop | None]]:
        """The shared guards with the land request between cancel and battery."""
        guards = _Base.stop_guards(self)
        guards.insert(
            2,
            lambda _: Stop(Outcome.ABORT, "land requested") if self.is_land_requested() else None,
        )
        return guards

    def on_latch_changed(self, held: bool) -> None:
        """A latch asserted with no goal running stops the hold stream, as a preempt does."""
        if not held or self.is_busy() or self._phase in ("", "idle"):
            return
        self._set_idle()
        self._managed.down()
        self._airborne = False

    def vehicle_lost(self) -> str | None:
        """The quad left GUIDED or disarmed after it was airborne."""
        if not self._airborne:
            return None
        if self.uav.is_armed() and self.uav.mode() == "GUIDED":
            return None
        return "quad left GUIDED or disarmed"

    def vehicle_connected(self) -> bool:
        """The quad MAVROS link."""
        return self.uav.is_connected()

    def goal_phase(self) -> str:
        """CONNECT, ARM, TAKEOFF, GOTO, HOLD, FOLLOW, or idle."""
        return self._phase or "idle"

    def health_status(self) -> tuple[bytes, str, dict[str, object]]:
        """Quad mode and arming on top of connection, goal status, and goal phase."""
        level, message, values = super().health_status()
        values["mode"] = self.uav.mode()
        values["armed"] = self.uav.is_armed()
        values["airborne"] = self._airborne
        return level, message, values

    def on_health_tick(self) -> None:
        """Land when either battery is low and the quad is still armed in GUIDED."""
        which = self.battery_which()
        if which is None or not (self.uav.is_armed() and self.uav.mode() == "GUIDED"):
            return
        self.get_logger().error(f"battery low: {which}")
        if self.is_busy():
            self.request_land()
            return
        if not self._claim_landing():
            return
        try:
            self._land_now()
        finally:
            self._clear_landing()

    def step_period_s(self) -> float:
        """Match the setpoint rate so feedback and phase updates stay together."""
        return 1.0 / float(self.get_parameter("setpoint_rate_hz").value)

    def _declare(self) -> None:
        self.declare_parameter("mavros_ns", "/uav/mavros")
        self.declare_parameter("peer_mavros_ns", "/ugv/mavros")
        self.declare_parameter("pose_rate_hz", 50.0)
        self.declare_parameter("setpoint_rate_hz", 10.0)
        self.declare_parameter("arm_timeout_s", 300.0)
        self.declare_parameter("mode_timeout_s", 10.0)
        self.declare_parameter("phase_timeout_s", 120.0)
        self.declare_parameter("battery_low_fraction", Parameter.Type.DOUBLE)
        rate = float(self.get_parameter("setpoint_rate_hz").value)
        if not math.isfinite(rate) or rate <= 0.0:
            raise ValueError("setpoint_rate_hz must be finite and positive")
        self._airborne = False
        self._logged = ""
        self._active: Ros2UavControllerBase | None = None
        self._climb_m = 0.0
        self._phase = ""
        self._track_lost = False
        self._track_state = TrackStatus.ACQUIRING
        self._shutdown_done = False
        self._shutting_down = False
        self._landing = False
        self._next_cmd = 0.0

    def _bind_flight(self, cb: ReentrantCallbackGroup) -> None:
        self.phase_pub = Ros2FlightPhasePub(self, "/uav/flight_phase")
        self.create_subscription(
            TrackStatus, "/ugv/track_status", self._on_track, 10, callback_group=cb
        )
        self.create_service(Trigger, "~/land", self._on_land, callback_group=cb)

    def _bind_actions(self, cb: ReentrantCallbackGroup) -> None:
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

    def _on_goal(self, ctrl: Ros2UavControllerBase, request: Any) -> GoalResponse:
        with self._lock:
            shutting_down = self._shutting_down
        if shutting_down:
            return self.respond(False, "shutting down", goal=ctrl.goal_name)
        why = self.apply_battery_fraction()
        if why is None:
            why = ctrl.validate(request)
        return self.respond(why is None, why or "", goal=ctrl.goal_name)

    def _arm_controller(self, ctrl: Ros2UavControllerBase, request: Any) -> None:
        self._active = ctrl
        self._climb_m = ctrl.arm(request, default_height_m=self._last_goal_height_m)
        self._last_goal_height_m = ctrl.goal_height_m

    def _execute(self, ctrl: Ros2UavControllerBase, goal: Any) -> Any:
        self._arm_controller(ctrl, goal.request)
        stop = self.run(
            goal,
            startup=self._startup,
            step=lambda: ctrl.step(goal),
            teardown=self._teardown,
            feedback=self._feedback,
        )
        return finish_action(goal, ctrl.action_type.Result(), stop.outcome, stop.reason)

    def _on_parameters(self, params: list[Parameter]) -> SetParametersResult:
        """Check setpoint_rate_hz and delegate controller parameter updates."""
        for p in params:
            if p.name == "setpoint_rate_hz":
                try:
                    rate = float(p.value)
                except (ValueError, TypeError) as exc:
                    return SetParametersResult(successful=False, reason=str(exc))
                if not math.isfinite(rate) or rate <= 0.0:
                    return SetParametersResult(
                        successful=False, reason="setpoint_rate_hz must be finite and positive"
                    )
        for ctrl in self._controllers:
            res = ctrl.on_parameters(params)
            if not res.successful:
                return res
        return SetParametersResult(successful=True)

    def _on_track(self, msg: TrackStatus) -> None:
        lost = msg.state == TrackStatus.LOST
        with self._lock:
            changed = lost != self._track_lost
            self._track_lost = lost
            self._track_state = int(msg.state)
        if changed:
            self.get_logger().info("track lost" if lost else "track held")

    def _on_land(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        """Cancel the active goal so teardown lands, or land now when no goal is running."""
        if self.request_land():
            res.success, res.message = True, "land requested"
            return res
        pose = self.uav.pose()
        at_alt = self.uav.in_air() or (pose is not None and pose.pose.position.z >= 0.5)
        if not self.uav.is_armed() and not at_alt:
            res.success, res.message = True, "already on ground"
            return res
        if not self._claim_landing():
            res.success, res.message = True, "land requested"
            return res
        try:
            ok = self._land_now()
        finally:
            self._clear_landing()
        res.success = ok
        res.message = "LAND: disarmed" if ok else "LAND: timeout"
        return res

    def _startup(self, goal: Any) -> Stop | None:
        self._airborne = False
        self._logged = ""
        limit = float(self.get_parameter("phase_timeout_s").value)
        stop = self._wait_phase(goal, "CONNECT", self.uav.is_connected, limit)
        if stop:
            return stop
        if not self.uav.request_pose_rates(float(self.get_parameter("pose_rate_hz").value)):
            self.get_logger().warning("local-position message rate was not accepted")
        stop = self._wait_phase(goal, "CONNECT", self.uav.pose_ready, limit)
        if stop:
            return stop
        self._set_idle()
        failed = self._managed.up()
        if failed:
            return Stop(Outcome.ABORT, failed)
        stop = self._arm_guided(goal)
        if stop:
            return stop
        if self._already_high():
            self._airborne = True
            self._begin_run()
            return None
        if not self.uav.takeoff(self._climb_m):
            return Stop(Outcome.ABORT, "TAKEOFF: rejected")
        stop = self._wait_phase(goal, "TAKEOFF", self.uav.in_air, limit, self._distance)
        if stop:
            return stop
        self._airborne = True
        self._begin_run()
        return None

    def _begin_run(self) -> None:
        assert self._active is not None
        self._active.begin_run(self.now_s())
        self._phase = self._active.run_phase
        self._log(self._phase)

    def _arm_guided(self, goal: Any) -> Stop | None:
        self._next_cmd = 0.0
        return self._wait_phase(
            goal,
            "ARM",
            lambda: self.uav.is_armed() and self.uav.mode() == "GUIDED",
            self.uav.arm_timeout_s,
            tick=self._poke_guided,
        )

    def _land_now(self, timeout_s: float | None = None) -> bool:
        """Stop the hover stream, command LAND, confirm disarm, then idle and deactivate."""
        self._set_phase(FlightPhase.IDLE, phase="LAND")
        self._log("LAND")
        ok = self.uav.land() and self._wait_disarm(timeout_s=timeout_s)
        self._set_idle()
        self._managed.down()
        self._airborne = False
        return ok

    def _claim_landing(self) -> bool:
        with self._lock:
            if self._landing:
                return False
            self._landing = True
            return True

    def _clear_landing(self) -> None:
        with self._lock:
            self._landing = False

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
        self._set_phase(FlightPhase.POSE, phase="HOLD", target=hold)
        if hold is not None and not already_held:
            self.uav.send_pose(hold)

    def _teardown(self, outcome: Outcome, reason: str) -> str:
        ctrl = self._active
        armed = self.uav.is_armed()
        mode = self.uav.mode()
        if land_on_exit(reason, armed, mode):
            if ctrl is not None:
                ctrl.disarm()
            self._active = None
            ok = self._land_now()
            return reason + ("; landed" if ok else "; land timeout")
        if (
            outcome is not Outcome.PREEMPT
            and self._airborne
            and self.uav.is_armed()
            and self.uav.mode() == "GUIDED"
        ):
            self._hold_once()
            if ctrl is not None:
                ctrl.disarm()
            self._active = None
            return reason
        if ctrl is not None:
            ctrl.disarm()
        self._active = None
        self._set_idle()
        self._managed.down()
        self._airborne = False
        return reason

    def shutdown_land(self) -> None:
        """Refuse new goals and wait for the normal land path to disarm before exiting."""
        with self._lock:
            if self._shutdown_done:
                return
            self._shutdown_done = True
            self._shutting_down = True
        if not self.uav.is_connected():
            self.get_logger().warning("shutdown: mavros disconnected; land skipped")
            return
        try:
            end = time.monotonic() + SHUTDOWN_LAND_S
            if self.request_land():
                while self.is_busy() and time.monotonic() < end and rclpy.ok():
                    time.sleep(0.2)
                return
            if not (self.uav.is_armed() and self.uav.mode() == "GUIDED"):
                return
            if not self._claim_landing():
                while self._is_landing() and time.monotonic() < end and rclpy.ok():
                    time.sleep(0.2)
                return
            try:
                self._land_now(timeout_s=SHUTDOWN_LAND_S)
            finally:
                self._clear_landing()
        except Exception as exc:
            self.get_logger().error(f"shutdown land failed: {exc}")

    def _is_landing(self) -> bool:
        with self._lock:
            return self._landing

    def _wait_phase(
        self,
        goal: Any,
        phase: str,
        pred: Callable[[], bool],
        timeout_s: float,
        dist: Callable[[], float] | None = None,
        tick: Callable[[], None] | None = None,
    ) -> Stop | None:
        """Sleep on the node clock until ``pred``, a stop guard, or the timeout."""
        self._log(phase)
        end = self.now_s() + timeout_s
        while rclpy.ok():
            stop = self.poll(goal)
            if stop is not None:
                return stop
            if tick is not None:
                tick()
            if pred():
                return None
            if self.now_s() > end:
                return Stop(Outcome.ABORT, f"{phase}: timeout after {timeout_s:.0f} s")
            sample = Step(phase=phase, distance_m=dist() if dist else math.nan)
            self._feedback(goal, sample)
            self.sleep(self.step_period_s())
        return Stop(Outcome.ABORT, f"{phase}: shutdown")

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

    def _already_high(self) -> bool:
        return self.uav.is_armed() and self.uav.mode() == "GUIDED" and self.uav.in_air()

    def _distance(self) -> float:
        return self._active.distance_m() if self._active is not None else math.nan

    def _feedback(self, goal: Any, sample: Step) -> None:
        ctrl = self._active or self.hover
        fb = ctrl.make_feedback(sample)
        with self._lock:
            fb.track_lost = self._track_lost
            if isinstance(fb, FollowRover.Feedback):
                fb.track_state = self._track_state
        fb.uav_battery_low = self.uav.is_battery_low()
        fb.ugv_battery_low = self.ugv.is_battery_low()
        goal.publish_feedback(fb)

    def _set_idle(self) -> None:
        self._set_phase(FlightPhase.IDLE, phase="idle")

    def _set_phase(self, mode: str, *, phase: str, target: Any = None) -> None:
        self._phase = phase
        self.phase_pub.publish(mode, target, phase=phase)

    def _log(self, phase: str) -> None:
        self._phase = phase
        if phase != self._logged:
            self._logged = phase
            self.get_logger().info(f"phase {phase}")


def main() -> None:
    """Run the goal server. A signal lands the quad when it is still armed in GUIDED."""
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = UavGoalServer()
    ex = MultiThreadedExecutor(num_threads=max(4, os.cpu_count() or 4))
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
