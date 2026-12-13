#!/usr/bin/env python
"""Quad goal server: one HoverAt or FollowCar goal at a time.

Startup waits for MAVROS and a local pose, activates the beacon detector and
the setpoint controller, then sets GUIDED, arms, and takes off. The run loop
publishes the flight phase the setpoint controller streams. Teardown lands for
a battery failsafe, an explicit land request, or a canceled HoverAt once that
hover is achieved. A canceled or finished FollowCar leaves an airborne GUIDED
quad hovering. An operator-latch preempt deactivates the setpoint controller.
The controller and the detector are deactivated when the quad is not left in
the air.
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
from nav_msgs.msg import Odometry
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
from evader_interfaces.action import FollowCar, HoverAt
from evader_interfaces.msg import FlightPhase, TrackStatus
from evader_msg_io import Ros2FlightPhasePub, car_estimate_from_odom
from evader_py.guidance import viewing_follow as law

MANAGED = ("/uav/beacon_detector", "/uav/setpoint_controller")
SHUTDOWN_LAND_S = 45.0


def land_on_exit(reason: str, armed: bool, mode: str) -> bool:
    """Land for a battery failsafe or an explicit land request while armed in GUIDED.

    A finished FollowCar, a canceled FollowCar, or a HoverAt cancel that has not
    reached HOLD leaves an airborne quad hovering. An operator-latch preempt
    deactivates the setpoint controller in ``_teardown``. A canceled HoverAt
    that has reached HOLD lands there.
    """
    if not armed or mode != "GUIDED":
        return False
    return reason.startswith("battery low") or reason == "land requested"


class _Managed:
    """Configure, activate, and deactivate the detector and the setpoint controller."""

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
        """Deactivate the setpoint controller first, then the detector. Errors are logged."""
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
    """MAVROS server for one HoverAt or FollowCar goal at a time."""

    def __init__(self) -> None:
        """Declare parameters and connect MAVROS, lifecycle, and the two actions."""
        super().__init__("uav_goal_server", "/operator/uav_control_latch")
        self._declare()
        cb = self.callback_group
        ns = str(self.get_parameter("mavros_ns").value)
        peer = str(self.get_parameter("peer_mavros_ns").value)
        arm_s = float(self.get_parameter("arm_timeout_s").value)
        mode_s = float(self.get_parameter("mode_timeout_s").value)
        self.uav = UavMavrosClient(self, ns, arm_s, mode_s, None, callback_group=cb)
        self.ugv = VehicleMavrosClient(self, peer, arm_s, mode_s, None, callback_group=cb)
        self._batteries = [("uav", self.uav), ("ugv", self.ugv)]
        self._managed = _Managed(self, self.uav._call, cb)
        self._bind_flight(cb)
        self._bind_actions(cb)
        self.get_logger().info(f"mavros_ns={ns} managed={list(MANAGED)}")

    def stop_guards(self) -> list[Callable[[object], Stop | None]]:
        """A HoverAt cancel waits until the hover point is reached. A FollowCar cancel does not."""
        guards = super().stop_guards()

        def _cancel(goal: Any) -> Stop | None:
            if not goal.is_cancel_requested:
                self._cancel_t0 = None
                return None
            # Reach the hover point when the approach is still inside its phase budget.
            # Past that budget the cancel is honoured even if HOLD was never reached.
            if self._run_phase == "GOTO" and self._phase != "HOLD":
                if self._cancel_t0 is None:
                    self._cancel_t0 = self.now_s()
                limit = float(self.get_parameter("phase_timeout_s").value)
                if self.now_s() - self._cancel_t0 < limit:
                    return None
            return Stop(Outcome.CANCEL, "canceled")

        guards[1] = _cancel
        return guards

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
        self.declare_parameter("arrive_radius_m", 0.5)
        self.declare_parameter("arm_timeout_s", 300.0)
        self.declare_parameter("mode_timeout_s", 10.0)
        self.declare_parameter("phase_timeout_s", 120.0)
        self.declare_parameter("follow.height_m", Parameter.Type.DOUBLE)
        self.declare_parameter("follow.trail_m", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("battery_low_fraction", Parameter.Type.DOUBLE)
        self._airborne = False
        self._logged = ""
        self._target = None
        self._hold_s = 0.0
        self._duration_s = 0.0
        self._climb_m = 0.0
        self._run_phase = ""
        self._phase = ""
        self._phase_t0 = 0.0
        self._fb_type: type = HoverAt.Feedback
        self._track_lost = False
        self._car = None
        self._trail: tuple[tuple[float, float], ...] = ()
        self._height_m = 0.0
        self._cancel_t0: float | None = None
        self._shutdown_done = False
        self._landing = False
        self._next_cmd = 0.0

    def _bind_flight(self, cb: ReentrantCallbackGroup) -> None:
        self.phase_pub = Ros2FlightPhasePub(self, "/uav/flight_phase")
        self.create_subscription(Odometry, "/ugv/odom", self._on_car, 10, callback_group=cb)
        self.create_subscription(
            TrackStatus, "/ugv/track_status", self._on_track, 10, callback_group=cb
        )
        self.create_service(Trigger, "~/land", self._on_land, callback_group=cb)

    def _bind_actions(self, cb: ReentrantCallbackGroup) -> None:
        ActionServer(
            self,
            HoverAt,
            "~/hover_at",
            execute_callback=self._execute_hover,
            goal_callback=self._on_hover,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=cb,
        )
        ActionServer(
            self,
            FollowCar,
            "~/follow_car",
            execute_callback=self._execute_follow,
            goal_callback=self._on_follow,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=cb,
        )

    def _on_hover(self, _goal: HoverAt.Goal) -> GoalResponse:
        why = self._apply_fraction()
        return self.respond(why is None, why or "", goal="HoverAt")

    def _on_follow(self, _goal: FollowCar.Goal) -> GoalResponse:
        why = self._apply_fraction() or self._load_gains()
        return self.respond(why is None, why or "", goal="FollowCar")

    def _on_car(self, msg: Odometry) -> None:
        with self._lock:
            self._car = car_estimate_from_odom(msg)

    def _on_track(self, msg: TrackStatus) -> None:
        lost = msg.state == TrackStatus.LOST
        with self._lock:
            changed = lost != self._track_lost
            self._track_lost = lost
        if changed:
            self.get_logger().info("track lost" if lost else "track held")

    def _on_land(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        """Cancel the active goal so teardown lands, or land now when no goal is running."""
        if self.request_land():
            res.success, res.message = True, "land requested"
            return res
        if not self.uav.is_armed():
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

    def _execute_hover(self, goal: Any) -> HoverAt.Result:
        self._arm_hover(goal.request)
        stop = self.run(
            goal,
            startup=self._startup,
            step=self._step_hover,
            teardown=self._teardown,
            feedback=self._feedback,
        )
        return finish_action(goal, HoverAt.Result(), stop.outcome, stop.reason)

    def _execute_follow(self, goal: Any) -> FollowCar.Result:
        why = self._load_gains()
        if why:
            result = FollowCar.Result()
            result.success, result.message = False, why
            goal.abort()
            self.release()
            return result
        self._arm_follow(goal.request)
        stop = self.run(
            goal,
            startup=self._startup,
            step=self._step_follow,
            teardown=self._teardown,
            feedback=self._feedback,
        )
        return finish_action(goal, FollowCar.Result(), stop.outcome, stop.reason)

    def _arm_hover(self, request: HoverAt.Goal) -> None:
        target = request.target
        quat = target.pose.orientation
        if quat.x == quat.y == quat.z == quat.w == 0.0:
            pose = self.uav.pose()
            if pose is not None:
                target.pose.orientation = pose.pose.orientation
        self._target = target
        self._hold_s = float(request.hold_s)
        self._climb_m = float(target.pose.position.z)
        self._run_phase = "GOTO"
        self._fb_type = HoverAt.Feedback
        self._cancel_t0 = None

    def _arm_follow(self, request: FollowCar.Goal) -> None:
        self._target = None
        self._duration_s = float(request.duration_s)
        self._climb_m = self._height_m
        self._cancel_t0 = None
        self._run_phase = "FOLLOW"
        self._fb_type = FollowCar.Feedback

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
        self._airborne = True
        if self._already_high():
            self._begin_run()
            return None
        if not self.uav.takeoff(self._climb_m):
            return Stop(Outcome.ABORT, "TAKEOFF: rejected")
        stop = self._wait_phase(goal, "TAKEOFF", self._at_climb, limit, self._distance)
        if stop:
            return stop
        self._begin_run()
        return None

    def _begin_run(self) -> None:
        self._phase = self._run_phase
        self._phase_t0 = self.now_s()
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

    def _land_now(self) -> bool:
        """Land, confirm disarm, and deactivate the managed nodes."""
        self._set_idle()
        self._log("LAND")
        ok = self.uav.land() and self._wait_disarm()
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

    def _step_hover(self, goal: Any) -> Step:
        dist = self._target_distance()
        radius = float(self.get_parameter("arrive_radius_m").value)
        if self._phase == "GOTO" and dist < radius:
            self._phase = "HOLD"
            self._phase_t0 = self.now_s()
            self._log("HOLD")
        self._set_phase(FlightPhase.POSE, phase=self._phase, target=self._target)
        held = self.now_s() - self._phase_t0
        # Arrival with a cancel pending is not success. The next poll lands.
        done = self._phase == "HOLD" and held >= self._hold_s and not goal.is_cancel_requested
        return Step(done=done, phase=self._phase, distance_m=dist)

    def _step_follow(self, _goal: Any) -> Step:
        self._set_phase(FlightPhase.FOLLOW, phase="FOLLOW")
        elapsed = self.now_s() - self._phase_t0
        done = self._duration_s > 0.0 and elapsed >= self._duration_s
        return Step(done=done, phase="FOLLOW", distance_m=self._follow_distance())

    def _teardown(self, outcome: Outcome, reason: str) -> str:
        armed = self.uav.is_armed()
        mode = self.uav.mode()
        # Cancel of a hover lands only after HOLD. Cancel of a follow holds.
        hover_cancel = (
            outcome is Outcome.CANCEL
            and self._run_phase == "GOTO"
            and self._phase == "HOLD"
            and armed
            and mode == "GUIDED"
        )
        if land_on_exit(reason, armed, mode) or hover_cancel:
            ok = self._land_now()
            return reason + ("; landed" if ok else "; land timeout")
        if (
            outcome is not Outcome.PREEMPT
            and self._airborne
            and self.uav.is_armed()
            and self.uav.mode() == "GUIDED"
        ):
            self._set_phase(FlightPhase.POSE, phase="HOLD", target=self.uav.pose())
            return reason
        self._set_idle()
        self._managed.down()
        self._airborne = False
        return reason

    def shutdown_land(self) -> None:
        """Best-effort LAND when the process exits armed in GUIDED."""
        if self._shutdown_done:
            return
        self._shutdown_done = True
        if not self.uav.is_connected():
            self.get_logger().warning("shutdown: mavros disconnected; land skipped")
            return
        if not (self.uav.is_armed() and self.uav.mode() == "GUIDED"):
            return
        try:
            self._set_idle()
            end = time.monotonic() + SHUTDOWN_LAND_S
            next_cmd = 0.0
            while time.monotonic() < end and rclpy.ok():
                if not self.uav.is_armed():
                    break
                now = time.monotonic()
                if now >= next_cmd and self.uav.mode() != "LAND":
                    self.uav.command_mode("LAND")
                    next_cmd = now + 0.5
                time.sleep(0.2)
            self._managed.down()
        except Exception as exc:
            self.get_logger().error(f"shutdown land failed: {exc}")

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

    def _wait_disarm(self) -> bool:
        end = self.now_s() + float(self.get_parameter("phase_timeout_s").value)
        while rclpy.ok() and self.now_s() < end:
            if not self.uav.is_armed():
                return True
            self.sleep(0.5)
        return not self.uav.is_armed()

    def _already_high(self) -> bool:
        pose = self.uav.pose()
        radius = float(self.get_parameter("arrive_radius_m").value)
        return bool(
            self.uav.is_armed()
            and self.uav.mode() == "GUIDED"
            and pose is not None
            and pose.pose.position.z > radius
        )

    def _at_climb(self) -> bool:
        pose = self.uav.pose()
        radius = float(self.get_parameter("arrive_radius_m").value)
        return pose is not None and pose.pose.position.z > self._climb_m - radius

    def _distance(self) -> float:
        if self._run_phase == "FOLLOW":
            return self._follow_distance()
        return self._target_distance()

    def _target_distance(self) -> float:
        pose, target = self.uav.pose(), self._target
        if pose is None or target is None:
            return math.nan
        a, b = pose.pose.position, target.pose.position
        return math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))

    def _follow_distance(self) -> float:
        with self._lock:
            car, trail = self._car, self._trail
        pose = self.uav.pose()
        if pose is None or car is None or not trail:
            return math.nan
        sx, sy = law.viewing_point(car[0], trail)
        return math.hypot(sx - pose.pose.position.x, sy - pose.pose.position.y)

    def _feedback(self, goal: Any, sample: Step) -> None:
        fb = self._fb_type(phase=sample.phase, distance_m=sample.distance_m)
        with self._lock:
            fb.track_lost = self._track_lost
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

    def _apply_fraction(self) -> str | None:
        fraction = _fraction(self)
        if fraction is None:
            return "battery_low_fraction must be in (0, 1]"
        for _name, client in self._batteries:
            client.set_battery_fraction(fraction)
        return None

    def _load_gains(self) -> str | None:
        try:
            self._trail = _trail(self)
            self._height_m = _height(self)
        except (ValueError, TypeError) as exc:
            return str(exc)
        return None


def _fraction(node: UavGoalServer) -> float | None:
    from rclpy.exceptions import ParameterUninitializedException

    try:
        value = node.get_parameter("battery_low_fraction").value
    except ParameterUninitializedException:
        return None
    if value is None or not math.isfinite(value) or not (0.0 < float(value) <= 1.0):
        return None
    return float(value)


def _trail(node: UavGoalServer) -> tuple[tuple[float, float], ...]:
    """Trail table for the feedback distance. The command gains live on the setpoint controller."""
    raw = list(node.get_parameter("follow.trail_m").value or [])
    if not raw or len(raw) % 2:
        raise ValueError("follow.trail_m must hold (speed, distance) pairs")
    return law.require_trail(tuple(zip(raw[0::2], raw[1::2], strict=False)))


def _height(node: UavGoalServer) -> float:
    """Follow height above the map origin."""
    height = node.get_parameter("follow.height_m").value
    if height is None or not math.isfinite(float(height)) or float(height) <= 0.0:
        raise ValueError("follow.height_m must be finite and positive")
    return float(height)


def main() -> None:
    """Run the goal server. A signal lands the quad when it is still armed in GUIDED."""
    rclpy.init()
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
