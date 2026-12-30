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
import xml.etree.ElementTree as ET
from collections.abc import Callable
from typing import Any

import rclpy
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.parameter import Parameter
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster

from evader_guidance.flight_phase import FlightPhaseReport
from evader_guidance.goal_server_base import (
    ActionStep,
    GoalOutcome,
    finish_action,
    parse_authority,
)
from evader_guidance.goal_server_base import GoalServerBase as _Base
from evader_guidance.track_watch import TrackWatch
from evader_guidance.uav_controller import (
    TAKEOFF_CLEARANCE_M,
    FollowController,
    GuidedController,
    HoverController,
    Ros2UavControllerBase,
)
from evader_interfaces.action import UavFollow
from evader_interfaces.msg import FlightPhase
from evader_py.estimation.description import model_urdf_text
from evader_py.guidance.goal_core import (
    BeginControllerRun,
    CommandArm,
    CommandLand,
    CommandMode,
    CommandTakeoff,
    DisarmController,
    Effect,
    FinishGoal,
    HoldPoseOnce,
    Log,
    LogPhase,
    PublishFlightPhase,
    PublishUavFeedback,
    RequestPoseRates,
    SetManagedNodes,
    UavConfig,
    UavGoalCore,
    UavPhase,
    UavSnapshot,
    land_on_exit,
)
from evader_ros.lifecycle import ManagedNodes
from evader_ros.mavros import UavMavrosClient
from evader_ros.qos import LATCHED

MANAGED = ("/uav/beacon_detector",)
SHUTDOWN_LAND_S = 45.0
__all__ = ["MANAGED", "SHUTDOWN_LAND_S", "TAKEOFF_CLEARANCE_M", "UavGoalServer", "land_on_exit"]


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


def _fixed_transforms(urdf: str) -> list[TransformStamped]:
    """The quad URDF's fixed joints, which hold the camera mounts."""
    out = []
    for joint in ET.fromstring(urdf).findall("joint[@type='fixed']"):
        origin = joint.find("origin")
        tf = TransformStamped()
        tf.header.frame_id = "uav/" + joint.find("parent").get("link")
        tf.child_frame_id = "uav/" + joint.find("child").get("link")
        t, q = tf.transform.translation, tf.transform.rotation
        t.x, t.y, t.z = map(float, origin.get("xyz").split())
        rpy = [float(v) for v in origin.get("rpy").split()]
        q.x, q.y, q.z, q.w = Rotation.from_euler("xyz", rpy).as_quat().tolist()
        out.append(tf)
    return out


class UavGoalServer(_Base):
    """MAVROS server for one ``Ros2UavControllerBase`` goal at a time."""

    def __init__(self, **node_kwargs: object) -> None:
        """Declare parameters and connect MAVROS, lifecycle, and registered controllers."""
        super().__init__(
            "uav_goal_server",
            "/operator/uav_control_latch",
            "/ugv/goal_server/low_power",
            **node_kwargs,
        )
        self._declare()
        self.declare_parameter("robot", Parameter.Type.STRING)
        robot = self.get_parameter("robot").value
        self._urdf_pub = self.create_publisher(String, "robot_description", LATCHED)
        urdf = model_urdf_text(robot)
        self._urdf_pub.publish(String(data=urdf))
        self._static_tf = StaticTransformBroadcaster(self)
        self._static_tf.sendTransform(_fixed_transforms(urdf))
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
        self.guided = GuidedController(self, self.uav, cb, **hooks)
        self.hover = HoverController(self, self.uav, cb, **hooks)
        self.follow = FollowController(self, self.uav, cb, track=self.track, **hooks)
        self._controllers: tuple[Ros2UavControllerBase, ...] = (
            self.guided,
            self.hover,
            self.follow,
        )
        for ctrl in self._controllers:
            ctrl.declare_parameters()
        self._last_goal_height_m = float(self.get_parameter("follow.height_m").value)
        self._active: Ros2UavControllerBase | None = None
        self._core = UavGoalCore(self._config())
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

    # Slot, latch, and health. The core owns the state; effects run outside the lock.

    def vehicle_connected(self) -> bool:
        """The quad MAVROS link."""
        return self.uav.is_connected()

    def goal_phase(self) -> str:
        """CONNECT, ARM, TAKEOFF, GOTO, HOLD, FOLLOW, LAND, or idle."""
        return self.phases.phase or "idle"

    def health_status(self) -> tuple[bytes, str, dict[str, object]]:
        """Quad mode and arming on top of connection, goal status, and goal phase."""
        level, message, values = super().health_status()
        values["mode"] = self.uav.mode()
        values["armed"] = self.uav.is_armed()
        with self._lock:
            values["airborne"] = self._core.airborne
        return level, message, values

    def step_period_s(self) -> float:
        """Match the setpoint rate so feedback and phase updates stay together."""
        return 1.0 / float(self.get_parameter("setpoint_rate_hz").value)

    def shutdown_land(self) -> None:
        """Refuse new goals and wait for the normal land path to disarm before exiting."""
        with self._lock:
            if not self._core.begin_shutdown():
                return
        if not self.uav.is_connected():
            self.get_logger().warning("shutdown: mavros disconnected; land skipped")
            return
        try:
            end = time.monotonic() + SHUTDOWN_LAND_S
            if self.request_low_power():
                _wall_wait(self.is_busy, end)
                return
            if not self.uav.is_autonomous_armed():
                return
            snap = self._snapshot()
            with self._lock:
                effects = self._core.start_landing(snap, SHUTDOWN_LAND_S)
            if effects is None:
                _wall_wait(self._landing_now, end)
            else:
                self._drive_landing(effects)
        except Exception as exc:
            self.get_logger().error(f"shutdown land failed: {exc}")

    # Setup and callbacks.

    def _declare(self) -> None:
        self.declare_parameter("mavros_ns", "/uav/mavros")
        self.declare_parameter("pose_rate_hz", 20.0)
        self.declare_parameter("setpoint_rate_hz", 10.0)
        self.declare_parameter("arm_timeout_s", 300.0)
        self.declare_parameter("mode_timeout_s", 10.0)
        self.declare_parameter("phase_timeout_s", 120.0)
        why = _rate_error(self.get_parameter("setpoint_rate_hz").value)
        if why:
            raise ValueError(why)

    def _config(self) -> UavConfig:
        """Timing read from the parameters at the start of each goal or landing."""
        return UavConfig(
            pose_rate_hz=float(self.get_parameter("pose_rate_hz").value),
            arm_timeout_s=self.uav.arm_timeout_s,
            phase_timeout_s=float(self.get_parameter("phase_timeout_s").value),
            shutdown_land_s=SHUTDOWN_LAND_S,
        )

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

    def _on_low_power(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        """Stop the running goal, or land an idle quad that is armed or airborne."""
        snap, config = self._snapshot(), self._config()
        with self._lock:
            self._core.config = config
            ok, message, effects = self._core.on_low_power(snap)
        if ok is not None:
            self._apply_effects(effects)
            res.success, res.message = ok, message
            return res
        landed = self._drive_landing(effects)
        res.success = landed
        res.message = "LAND: disarmed" if landed else "LAND: timeout"
        return res

    # Goal.

    def _on_goal(self, ctrl: Ros2UavControllerBase, request: Any) -> GoalResponse:
        why = ctrl.validate(request)
        try:
            authority = parse_authority(getattr(request, "authority", 0))
        except ValueError as exc:
            why = why or str(exc)
            authority = parse_authority(0)
        with self._lock:
            invalid = why is not None or self._core.shutting_down
            error = self._core.on_goal(
                valid=why is None,
                why=why or "",
                name=ctrl.goal_name,
                authority=authority,
            )
        if error is None:
            return GoalResponse.ACCEPT
        # Separate lines: rclpy records severity per call site and rejects a change.
        if invalid:
            self.get_logger().error(f"goal rejected: {error}")
        else:
            self.get_logger().info(f"goal rejected: {error}")
        return GoalResponse.REJECT

    def _execute(self, ctrl: Ros2UavControllerBase, goal: Any) -> Any:
        if not self.wait_handoff():
            self.release()
            return finish_action(
                goal, ctrl.action_type.Result(), GoalOutcome.ABORT, "preemption handoff timeout"
            )
        self._active = ctrl
        climb_m = ctrl.arm(goal.request, default_height_m=self._last_goal_height_m)
        self._last_goal_height_m = ctrl.goal_height_m
        self.phases.reset_log()
        finished = self._run(ctrl, goal, climb_m)
        self.notify_slot()
        return finish_action(goal, ctrl.action_type.Result(), finished.outcome, finished.reason)

    def _run(self, ctrl: Ros2UavControllerBase, goal: Any, climb_m: float) -> FinishGoal:
        """Startup, the run loop, and teardown, until the core finishes the goal."""
        try:
            snap, config = self._snapshot(goal), self._config()
            with self._lock:
                self._core.config = config
                effects = self._core.start(snap, climb_m, run_modes=ctrl.run_modes)
            finished = self._apply_effects(effects, goal)
            while finished is None and rclpy.ok():
                with self._lock:
                    running = self._core.phase is UavPhase.RUN
                sample = ctrl.step(goal) if running else None
                snap = self._snapshot(goal, sample=sample)
                with self._lock:
                    effects = self._core.tick(snap)
                    landing = self._core.phase is UavPhase.LANDING
                finished = self._apply_effects(effects, goal)
                if finished is None:
                    self.sleep(0.5 if landing else self.step_period_s())
            if finished is None:
                snap = self._snapshot(goal)
                with self._lock:
                    effects = self._core.force_abort("shutdown", snap)
                finished = self._apply_effects(effects, goal)
        except Exception as exc:
            self.get_logger().error(f"goal failed: {exc}")
            snap = self._snapshot(goal)
            with self._lock:
                effects = self._core.force_abort(str(exc), snap)
            return self._apply_effects(effects, goal) or FinishGoal(GoalOutcome.ABORT, str(exc))
        return finished or FinishGoal(GoalOutcome.ABORT, "shutdown")

    def _drive_landing(self, effects: list[Effect]) -> bool:
        """Apply a landing begun with no goal running and tick it until it ends."""
        self._apply_effects(effects)
        while rclpy.ok() and self._landing_now():
            self.sleep(0.5)
            snap = self._snapshot()
            with self._lock:
                effects = self._core.tick(snap)
            self._apply_effects(effects)
        with self._lock:
            return bool(self._core.land_ok)

    def _landing_now(self) -> bool:
        with self._lock:
            return self._core.phase is UavPhase.LANDING

    def _feedback(self, goal: Any, sample: ActionStep) -> None:
        fb = (self._active or self.hover).make_feedback(sample)
        lost, state = self.track.snapshot()
        fb.track_lost = lost
        if isinstance(fb, UavFollow.Feedback):
            fb.track_state = state
        goal.publish_feedback(fb)

    # Effects.

    def _snapshot(self, goal: Any = None, *, sample: ActionStep | None = None) -> UavSnapshot:
        pose = self.uav.pose()
        return UavSnapshot(
            now_s=self.now_s(),
            connected=self.uav.is_connected(),
            pose_ready=pose is not None,
            armed=self.uav.is_armed(),
            mode=self.uav.mode(),
            in_air=self.uav.in_air(),
            alt_m=pose.pose.position.z if pose is not None else math.nan,
            flight_phase=self.phases.phase,
            distance_m=self._distance(),
            cancel=bool(goal is not None and goal.is_cancel_requested),
            sample=sample,
        )

    def _apply_effects(self, effects: list[Effect], goal: Any = None) -> FinishGoal | None:
        """Run the core's effects in order. Call without ``self._lock``.

        A blocking command feeds its result back to the core, and the follow-up
        effects run next. Returns the FinishGoal, if any. A failure while a
        FinishGoal is still queued aborts with the error appended to its reason.
        """
        queue = list(effects)
        finish: FinishGoal | None = None
        try:
            while queue:
                effect = queue.pop(0)
                if isinstance(effect, FinishGoal):
                    finish = effect
                else:
                    queue[:0] = self._dispatch(effect, goal)
        except Exception as exc:
            pending = next((e for e in queue if isinstance(e, FinishGoal)), None)
            if pending is None:
                raise
            self.get_logger().error(f"teardown failed: {exc}")
            return FinishGoal(GoalOutcome.ABORT, f"{pending.reason}; teardown failed: {exc}")
        return finish

    def _dispatch(self, effect: Effect, goal: Any) -> list[Effect]:
        """Perform one effect. A blocking command returns the core's follow-up effects."""
        match effect:
            case SetManagedNodes(active=True):
                error = self._managed.up()
                snap = self._snapshot(goal)
                with self._lock:
                    return self._core.on_managed_up_result(error, snap)
            case CommandTakeoff(climb_m=climb_m):
                ok = self.uav.takeoff(climb_m)
                snap = self._snapshot(goal)
                with self._lock:
                    return self._core.on_takeoff_result(ok, snap)
            case CommandLand():
                ok = self.uav.land()
                snap = self._snapshot(goal)
                with self._lock:
                    return self._core.on_land_result(ok, snap)
            case _:
                self._command(effect, goal)
        return []

    def _command(self, effect: Effect, goal: Any) -> None:
        """Vehicle and controller effects that do not block."""
        match effect:
            case SetManagedNodes(active=False):
                self._managed.down()
            case RequestPoseRates(rate_hz=rate_hz):
                if not self.uav.request_pose_rates(rate_hz):
                    self.get_logger().warning("local-position message rate was not accepted")
            case CommandMode(mode=mode):
                self.uav.command_mode(mode)
            case CommandArm(arm=arm):
                self.uav.command_arm(arm)
            case HoldPoseOnce():
                self._hold_once()
            case BeginControllerRun(now_s=now_s):
                assert self._active is not None
                self._active.begin_run(now_s)
                self.phases.log(self._active.run_phase)
            case DisarmController():
                if self._active is not None:
                    self._active.disarm()
                self._active = None
            case _:
                self._report(effect, goal)

    def _report(self, effect: Effect, goal: Any) -> None:
        """Phase, feedback, and log effects."""
        match effect:
            case LogPhase(phase=phase):
                self.phases.log(phase)
            case PublishFlightPhase(phase="idle"):
                self.phases.idle()
            case PublishFlightPhase(phase=phase):
                self.phases.publish(FlightPhase.IDLE, phase=phase)
            case PublishUavFeedback(sample=sample):
                if goal is not None:
                    self._feedback(goal, sample)
            case Log(level="info", message=message):
                self.get_logger().info(message)
            case Log(level="warning", message=message):
                self.get_logger().warning(message)
            case _:
                raise TypeError(f"unexpected effect {effect!r}")

    def _hold_once(self) -> None:
        """HOLD telemetry and at most one pose from the active controller."""
        if self._active is not None:
            hold, already_held = self._active.hold_pose()
        else:
            hold, already_held = self.uav.pose(), False
        self.phases.publish(FlightPhase.POSE, phase="HOLD", target=hold)
        if hold is not None and not already_held:
            self.uav.send_pose(hold)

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
