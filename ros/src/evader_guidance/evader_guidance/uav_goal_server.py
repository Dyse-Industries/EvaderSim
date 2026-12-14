#!/usr/bin/env python
"""Quad goal server: one HoverAt or FollowRover goal at a time.

Startup waits for MAVROS and a local pose, activates the beacon detector, then
sets GUIDED, arms, and takes off. The goal server is the only in-flight setpoint
publisher: hover sends a pose via ``UavMavrosClient.send_pose`` and follow runs
``SpectatorController`` and sends velocity + altitude via ``UavMavrosClient.send_vel_alt``.
Teardown lands for a battery failsafe or an explicit land request, with no setpoint.
A canceled or finished goal leaves an airborne GUIDED quad in a pose hold: one pose,
then nothing. An operator-latch preempt publishes idle and deactivates the detector.
Idle publishes no setpoint.
"""

from __future__ import annotations

import math
import os
import signal
import threading
import time
from collections.abc import Callable, Mapping
from typing import Any

import rclpy
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State as LifeState
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import Odometry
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
from evader_interfaces.action import FollowRover, HoverAt
from evader_interfaces.msg import FlightPhase, TrackStatus
from evader_msg_io import Ros2FlightPhasePub, rover_estimate_from_odom, yaw_of
from evader_py.guidance.spectate import FollowGains, QuadState, SpectatorController

MANAGED = ("/uav/beacon_detector",)
SHUTDOWN_LAND_S = 45.0
TAKEOFF_CLEARANCE_M = 1.0  # follow takeoff only leaves the ground; the follow command climbs
_FOLLOW_DEFAULTS: dict[str, float | list[float]] = {
    "kp": 0.5,
    "kff": 1.0,
    "kz": 0.5,
    "height_m": 20.0,
    "coast_height_m": 20.0,
    "v_max": 10.0,
    "vz_max": 1.0,
    "k_yaw": 0.5,
    "yaw_rate_max": 1.0,
    "stale_s": 30.0,
    "max_command_rate_hz": 200.0,
    "trail_m": [0.0, 0.0],
}


def land_on_exit(reason: str, armed: bool, mode: str) -> bool:
    """Land for a battery failsafe or an explicit land request while armed in GUIDED.

    A finished or canceled goal leaves an airborne quad hovering. Arrival at the
    hover point is not a land condition. An operator-latch preempt deactivates
    the setpoint controller in ``_teardown``.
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
    """MAVROS server for one HoverAt or FollowRover goal at a time."""

    def __init__(self) -> None:
        """Declare parameters and connect MAVROS, lifecycle, and the two actions."""
        super().__init__("uav_goal_server", "/operator/uav_control_latch")
        self._declare()
        self.add_on_set_parameters_callback(self._on_follow_params)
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
        self.declare_parameter("arrive_radius_m", 0.5)
        self.declare_parameter("arm_timeout_s", 300.0)
        self.declare_parameter("mode_timeout_s", 10.0)
        self.declare_parameter("phase_timeout_s", 120.0)
        self.declare_parameter("battery_low_fraction", Parameter.Type.DOUBLE)
        for name, value in _FOLLOW_DEFAULTS.items():
            self.declare_parameter(f"follow.{name}", value)
        self._spectator, self._max_cmd_rate_hz = self._build_spectator()
        self._goal_spectator: SpectatorController | None = None
        self._active_goal_height_m = float(self.get_parameter("follow.height_m").value)
        self._last_goal_height_m = self._active_goal_height_m
        rate = float(self.get_parameter("setpoint_rate_hz").value)
        if not math.isfinite(rate) or rate <= 0.0:
            raise ValueError("setpoint_rate_hz must be finite and positive")
        self._airborne = False
        self._held = False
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
        self._track_state = TrackStatus.ACQUIRING
        self._rover = None
        self._shutdown_done = False
        self._landing = False
        self._next_cmd = 0.0
        self._cmd_lock = threading.Lock()
        self._last_cmd_s = -math.inf

    def _bind_flight(self, cb: ReentrantCallbackGroup) -> None:
        self.phase_pub = Ros2FlightPhasePub(self, "/uav/flight_phase")
        self.create_subscription(Odometry, "/ugv/odom", self._on_rover, 10, callback_group=cb)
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
            FollowRover,
            "~/follow_rover",
            execute_callback=self._execute_follow,
            goal_callback=self._on_follow,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=cb,
        )

    def _on_hover(self, goal: HoverAt.Goal) -> GoalResponse:
        why = self.apply_battery_fraction()
        if why is None:
            z = float(goal.target.pose.position.z)
            hold = float(goal.hold_s)
            if not math.isfinite(z) or z < 0.0:
                why = "hover height must be finite and non-negative"
            elif not math.isfinite(hold) or hold < 0.0:
                why = "hold_s must be finite and non-negative"
        return self.respond(why is None, why or "", goal="HoverAt")

    def _on_follow(self, goal: FollowRover.Goal) -> GoalResponse:
        why = self.apply_battery_fraction()
        if why is None:
            dur = float(goal.duration_s)
            height_m = float(getattr(goal, "height_m", 0.0))
            coast_height_m = float(getattr(goal, "coast_height_m", 0.0))
            if not math.isfinite(dur) or dur < 0.0:
                why = "duration_s must be finite and non-negative"
            elif not math.isfinite(height_m) or height_m < 0.0:
                why = "follow height_m must be finite and non-negative"
            elif not math.isfinite(coast_height_m) or coast_height_m < 0.0:
                why = "follow coast_height_m must be finite and non-negative"
        return self.respond(why is None, why or "", goal="FollowRover")

    def _follow_val(self, name: str, overrides: Mapping[str, object]) -> object:
        return overrides[name] if name in overrides else self.get_parameter(f"follow.{name}").value

    def _build_spectator(
        self, overrides: Mapping[str, object] = ()
    ) -> tuple[SpectatorController, float]:
        ov = overrides if isinstance(overrides, Mapping) else {}
        coast = float(self._follow_val("coast_height_m", ov))
        stale_s = float(self._follow_val("stale_s", ov))
        max_rate = float(self._follow_val("max_command_rate_hz", ov))
        for name, value in (
            ("coast_height_m", coast),
            ("stale_s", stale_s),
            ("max_command_rate_hz", max_rate),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"follow.{name} must be finite and positive")
        raw = list(self._follow_val("trail_m", ov) or [])
        if len(raw) % 2:
            raise ValueError("follow.trail_m must hold (speed, distance) pairs")
        gains = FollowGains(
            kp=float(self._follow_val("kp", ov)),
            kff=float(self._follow_val("kff", ov)),
            kz=float(self._follow_val("kz", ov)),
            height_m=float(self._follow_val("height_m", ov)),
            v_max=float(self._follow_val("v_max", ov)),
            vz_max=float(self._follow_val("vz_max", ov)),
            k_yaw=float(self._follow_val("k_yaw", ov)),
            yaw_rate_max=float(self._follow_val("yaw_rate_max", ov)),
            trail=tuple(zip(raw[0::2], raw[1::2], strict=False)),
        )
        return SpectatorController(gains, stale_s=stale_s), max_rate

    def _on_follow_params(self, params: list[Parameter]) -> SetParametersResult:
        """Check follow.* and setpoint_rate_hz changes as a whole and swap atomically."""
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
        changed = {
            p.name.removeprefix("follow."): p.value for p in params if p.name.startswith("follow.")
        }
        if not changed:
            return SetParametersResult(successful=True)
        try:
            spectator, max_rate = self._build_spectator(changed)
        except (ValueError, TypeError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        with self._cmd_lock:
            self._spectator = spectator
            self._max_cmd_rate_hz = max_rate
        return SetParametersResult(successful=True)

    def _on_rover(self, msg: Odometry) -> None:
        with self._lock:
            self._rover = rover_estimate_from_odom(msg)
        if self._phase == "FOLLOW":
            self._send_follow()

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

    def _execute_hover(self, goal: Any) -> HoverAt.Result:
        self._arm_hover(goal.request)
        stop = self.run(
            goal,
            startup=self._startup,
            step=lambda: self._step_hover(goal),
            teardown=self._teardown,
            feedback=self._feedback,
        )
        return finish_action(goal, HoverAt.Result(), stop.outcome, stop.reason)

    def _execute_follow(self, goal: Any) -> FollowRover.Result:
        self._arm_follow(goal.request)
        stop = self.run(
            goal,
            startup=self._startup,
            step=lambda: self._step_follow(goal),
            teardown=self._teardown,
            feedback=self._feedback,
        )
        return finish_action(goal, FollowRover.Result(), stop.outcome, stop.reason)

    def _arm_hover(self, request: HoverAt.Goal) -> None:
        target = request.target
        pose = self.uav.pose()
        if getattr(request, "current_xy", False) and pose is not None:
            target.pose.position.x = pose.pose.position.x
            target.pose.position.y = pose.pose.position.y
        if float(target.pose.position.z) == 0.0:
            target.pose.position.z = self._last_goal_height_m
        quat = target.pose.orientation
        if quat.x == quat.y == quat.z == quat.w == 0.0 and pose is not None:
            target.pose.orientation = pose.pose.orientation
        self._target = target
        self._hold_s = float(request.hold_s)
        self._active_goal_height_m = float(target.pose.position.z)
        self._last_goal_height_m = self._active_goal_height_m
        self._climb_m = self._active_goal_height_m
        self._run_phase = "GOTO"
        self._fb_type = HoverAt.Feedback
        self._held = False

    def _arm_follow(self, request: FollowRover.Goal) -> None:
        self._target = None
        self._duration_s = float(request.duration_s)
        height_m = float(getattr(request, "height_m", 0.0))
        coast_height_m = float(getattr(request, "coast_height_m", 0.0))
        overrides: dict[str, object] = {}
        if height_m > 0.0:
            overrides["height_m"] = height_m
        if coast_height_m > 0.0:
            overrides["coast_height_m"] = coast_height_m
        if overrides:
            spectator, _ = self._build_spectator(overrides)
            with self._cmd_lock:
                self._goal_spectator = spectator
        else:
            with self._cmd_lock:
                self._goal_spectator = None
        resolved_height = (
            height_m if height_m > 0.0 else float(self.get_parameter("follow.height_m").value)
        )
        self._active_goal_height_m = resolved_height
        self._last_goal_height_m = resolved_height
        self._climb_m = TAKEOFF_CLEARANCE_M
        self._run_phase = "FOLLOW"
        self._fb_type = FollowRover.Feedback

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
        """Stop the hover stream, command LAND, and confirm disarm.

        The setpoint controller is deactivated before the mode change. A pose
        that is still streaming holds GUIDED, so LAND never becomes the mode
        and the quad stays at the last hover.
        """
        self._set_idle()
        self._log("LAND")
        self._managed.down()
        ok = self.uav.land() and self._wait_disarm()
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
        if self._target is not None:
            self.uav.send_pose(self._target)
            if self._phase == "HOLD":
                self._held = True
        held = self.now_s() - self._phase_t0
        # A cancel ends the goal. It does not wait for arrival and it does not land.
        done = self._phase == "HOLD" and held >= self._hold_s and not goal.is_cancel_requested
        return Step(done=done, phase=self._phase, distance_m=dist)

    def _step_follow(self, _goal: Any) -> Step:
        self._set_phase(FlightPhase.FOLLOW, phase="FOLLOW")
        self._send_follow()
        elapsed = self.now_s() - self._phase_t0
        done = self._duration_s > 0.0 and elapsed >= self._duration_s
        return Step(done=done, phase="FOLLOW", distance_m=self._follow_distance())

    def _send_follow(self) -> None:
        """Compute one SpectatorController command and send it through MAVROS."""
        if not (self.uav.is_armed() and self.uav.mode() == "GUIDED"):
            return
        pose = self.uav.pose()
        vel = self.uav.velocity()
        with self._lock:
            rover = self._rover
        if pose is None or vel is None or rover is None:
            return
        now = self.now_s()
        with self._cmd_lock:
            if now - self._last_cmd_s < 1.0 / self._max_cmd_rate_hz:
                return
            self._last_cmd_s = now
            spectator = self._goal_spectator or self._spectator
        p = pose.pose.position
        quad = QuadState(
            p.x,
            p.y,
            p.z,
            yaw_of(pose.pose.orientation),
            vel.twist.linear.x,
            vel.twist.linear.y,
        )
        cmd = spectator.step(rover[0], quad, now - rover[1])
        self.uav.send_vel_alt(cmd.vx, cmd.vy, cmd.z_m, cmd.yaw_rate)

    def _hold_once(self) -> None:
        """HOLD telemetry and at most one pose.

        A hover that already reached HOLD keeps ``goal.target`` without re-publishing.
        Otherwise holds current (x, y, yaw) at the altitude that goal used.
        """
        hover_held = self._phase == "HOLD" and self._held
        if hover_held:
            hold = self._target
        else:
            pose = self.uav.pose()
            if pose is not None:
                hold = PoseStamped()
                hold.header = pose.header
                hold.pose.position.x = pose.pose.position.x
                hold.pose.position.y = pose.pose.position.y
                hold.pose.position.z = self._active_goal_height_m
                hold.pose.orientation = pose.pose.orientation
            else:
                hold = None
        self._set_phase(FlightPhase.POSE, phase="HOLD", target=hold)
        if hold is not None and not hover_held:
            self.uav.send_pose(hold)

    def _teardown(self, outcome: Outcome, reason: str) -> str:
        with self._cmd_lock:
            self._goal_spectator = None
        armed = self.uav.is_armed()
        mode = self.uav.mode()
        if land_on_exit(reason, armed, mode):
            ok = self._land_now()
            return reason + ("; landed" if ok else "; land timeout")
        if (
            outcome is not Outcome.PREEMPT
            and self._airborne
            and self.uav.is_armed()
            and self.uav.mode() == "GUIDED"
        ):
            self._hold_once()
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
        return self.uav.is_armed() and self.uav.mode() == "GUIDED" and self.uav.in_air()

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
        """Horizontal distance to the rover. The viewing offset is the controller's trail."""
        with self._lock:
            rover = self._rover
        pose = self.uav.pose()
        if pose is None or rover is None:
            return math.nan
        return math.hypot(rover[0].x - pose.pose.position.x, rover[0].y - pose.pose.position.y)

    def _feedback(self, goal: Any, sample: Step) -> None:
        fb = self._fb_type(phase=sample.phase, distance_m=sample.distance_m)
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
