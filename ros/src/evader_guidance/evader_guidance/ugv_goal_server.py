#!/usr/bin/env python
"""Rover goal server: AP-mode actions (``~/manual``, ``~/guided``, ``~/auto``) and ``~/cancel``.

Startup cancels a pending disarm, enters the action's ArduRover mode, and arms
through MAVROS. Taking the operator control latch also arms a connected, healthy
rover (and retries on health ticks). Authority-based preemption hands off the
slot without scheduling a disarm. Teardown releases manual control and disarms
after a short delay unless preempted or the operator holds the latch.
"""

from __future__ import annotations

import contextlib
from typing import Any

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import String

from evader_guidance.goal_server_base import (
    GoalOutcome,
    finish_action,
    parse_authority,
)
from evader_guidance.goal_server_base import GoalServerBase as _Base
from evader_guidance.ugv_controller import (
    Ros2UgvController,
    Ros2UgvControllerBase,
    RoverInputs,
    UgvAutoController,
    UgvGuidedController,
    UgvManualController,
)
from evader_py.estimation.description import model_urdf_text
from evader_py.guidance.goal_core import (
    CancelDisarm,
    ClearDriveDebug,
    CommandArm,
    CommandMode,
    Effect,
    FinishGoal,
    Log,
    ScheduleDisarm,
    StopDrive,
    UgvGoalCore,
    UgvPhase,
    UgvSnapshot,
)
from evader_py.guidance.local_solver import RoverControlModel
from evader_py.guidance.plan import IlqrConfig
from evader_py.guidance.planning_model import RoverPlanningModel
from evader_py.vehicles.terrain_rover import ChassisParams
from evader_ros.mavros import DelayedDisarm, UgvMavrosClient
from evader_ros.models import ModelRecord
from evader_ros.qos import LATCHED


class UgvGoalServer(_Base):
    """MAVROS server exposing ArduRover mode actions (MANUAL, GUIDED, AUTO)."""

    def __init__(self, **node_kwargs: object) -> None:
        """Create the MAVROS client, rover models, inputs, and mode action servers."""
        super().__init__(
            "ugv_goal_server",
            "/operator/ugv_control_latch",
            "/uav/goal_server/low_power",
            **node_kwargs,
        )
        self.declare_parameter("mavros_ns", "/ugv/mavros")
        self.declare_parameter("arm_timeout_s", 30.0)
        self.declare_parameter("mode_timeout_s", 10.0)
        # Bring-up placeholder. Not a measured post-goal disarm delay.
        self.declare_parameter("disarm_delay_s", 2.0)
        self._ilqr_defaults = IlqrConfig().as_dict()
        for name, value in self._ilqr_defaults.items():
            self.declare_parameter(f"ilqr.{name}", value)
        self._ilqr_config = self._build_ilqr_config()
        self.declare_parameter("robot", Parameter.Type.STRING)
        robot = self.get_parameter("robot").value
        self.declare_parameter("terrain", Parameter.Type.STRING)
        terrain = self.get_parameter("terrain").value
        # Share of tire grip that plans may use, in (0, 1].
        self.declare_parameter("grip_fraction", Parameter.Type.DOUBLE)
        grip = self.get_parameter("grip_fraction").value
        self._urdf_pub = self.create_publisher(String, "robot_description", LATCHED)
        self._urdf_pub.publish(String(data=model_urdf_text(robot)))
        self.record = ModelRecord(self)
        self.record.record("rover", ChassisParams.from_robot(robot))
        cb = self.callback_group
        self.ugv = UgvMavrosClient(
            self,
            str(self.get_parameter("mavros_ns").value),
            float(self.get_parameter("arm_timeout_s").value),
            float(self.get_parameter("mode_timeout_s").value),
            callback_group=cb,
        )
        self.battery = self.ugv.battery
        self.inputs = RoverInputs(self, cb)
        self.controller = Ros2UgvController(self)
        self.disarm = DelayedDisarm(
            self,
            self.ugv,
            delay_s=lambda: float(self.get_parameter("disarm_delay_s").value),
            blocked=lambda: self.is_busy() or self.operator_latch(),
            callback_group=cb,
        )
        common = {"now_s": self.now_s, "step_period_s": self.step_period_s}
        self.manual = UgvManualController(
            self.ugv,
            self.inputs,
            self.controller,
            planning_model=RoverPlanningModel.load(robot, terrain, grip),
            control_model=RoverControlModel.load(robot, terrain, grip),
            get_config=self._get_ilqr_config,
            **common,
        )
        self.guided = UgvGuidedController(
            self.ugv,
            self.inputs,
            self.controller,
            arrival_radius_m=lambda: self._get_ilqr_config().arrival_radius_m,
            **common,
        )
        self.auto = UgvAutoController(self.ugv, self.inputs, self.controller, **common)
        self._controllers: tuple[Ros2UgvControllerBase, ...] = (
            self.manual,
            self.guided,
            self.auto,
        )
        self._active: Ros2UgvControllerBase | None = None
        self._core = UgvGoalCore(self.ugv.arm_timeout_s, self.ugv.namespace)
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
        self.add_on_set_parameters_callback(self._on_parameters)

    def _get_ilqr_config(self) -> IlqrConfig:
        with self._lock:
            return self._ilqr_config

    def _build_ilqr_config(self, overrides: dict[str, object] | None = None) -> IlqrConfig:
        """Build a validated ``IlqrConfig`` from declared ``ilqr.*`` ROS parameters."""
        ov = overrides or {}
        kwargs: dict[str, float | int] = {}
        for name, default in self._ilqr_defaults.items():
            raw = ov[name] if name in ov else self.get_parameter(f"ilqr.{name}").value
            kwargs[name] = int(raw) if isinstance(default, int) else float(raw)
        return IlqrConfig(**kwargs)  # type: ignore[arg-type]

    def _on_parameters(self, params: list[Any]) -> SetParametersResult:
        """Validate ``ilqr.*`` updates. The next ``UgvManual`` goal uses them."""
        overrides: dict[str, object] = {}
        for p in params:
            if p.name.startswith("ilqr."):
                key = p.name.removeprefix("ilqr.")
                if key in self._ilqr_defaults:
                    overrides[key] = p.value
        if not overrides:
            return SetParametersResult(successful=True)
        try:
            cfg = self._build_ilqr_config(overrides)
        except (TypeError, ValueError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        with self._lock:
            self._ilqr_config = cfg
        return SetParametersResult(successful=True)

    # Slot, latch, and health. The core owns the state; effects run outside the lock.

    def goal_phase(self) -> str:
        """Active AP mode while driving, otherwise idle."""
        with self._lock:
            return self._core.goal_phase

    def on_health_tick(self) -> None:
        """Retry arming while latched; schedule disarm when armed and idle."""
        snap = self._snapshot()
        with self._lock:
            effects = self._core.on_health_tick(snap)
        self._apply_effects(effects)

    def vehicle_connected(self) -> bool:
        """The rover MAVROS link."""
        return self.ugv.is_connected()

    def health_status(self) -> tuple[bytes, str, dict[str, object]]:
        """Rover mode and arming on top of connection, goal status, and goal phase."""
        level, message, values = super().health_status()
        values["mode"] = self.ugv.mode()
        values["armed"] = self.ugv.is_armed()
        return level, message, values

    def destroy_node(self) -> bool:
        """Release manual control and drop a pending disarm before the node exits."""
        self.disarm.cancel()
        with contextlib.suppress(Exception):
            self.ugv.release_manual_control()
        return super().destroy_node()

    # Goal.

    def _on_goal(self, ctrl: Ros2UgvControllerBase, request: Any) -> GoalResponse:
        why = ctrl.validate(request)
        try:
            authority = parse_authority(getattr(request, "authority", 0))
        except ValueError as exc:
            why = why or str(exc)
            authority = parse_authority(0)
        with self._lock:
            error, effects = self._core.on_goal(
                valid=why is None,
                why=why or "",
                name=ctrl.goal_name,
                authority=authority,
            )
        self._apply_effects(effects)
        if error is None:
            return GoalResponse.ACCEPT
        # Separate lines: rclpy records severity per call site and rejects a change.
        if why is None:
            self.get_logger().info(f"goal rejected: {error}")
        else:
            self.get_logger().error(f"goal rejected: {error}")
        return GoalResponse.REJECT

    def _execute(self, ctrl: Ros2UgvControllerBase, goal: Any) -> Any:
        if not self.wait_handoff():
            self.release()
            return finish_action(
                goal, ctrl.action_type.Result(), GoalOutcome.ABORT, "preemption handoff timeout"
            )
        if ctrl is self.manual:
            # EKF3 reports a pose only after its first PnP poses, just after the track locks.
            deadline = self.now_s() + self.ugv.arm_timeout_s
            while (
                self.inputs.not_ready() and self.now_s() < deadline and not goal.is_cancel_requested
            ):
                self.sleep(self.step_period_s())
        err = ctrl.prepare(goal.request)
        if err is not None:
            self.release()
            return finish_action(goal, ctrl.action_type.Result(), GoalOutcome.ABORT, err)
        self._active = ctrl
        finished = self._run(ctrl, goal)
        ctrl.disarm()
        self._active = None
        self.notify_slot()
        return finish_action(goal, ctrl.action_type.Result(), finished.outcome, finished.reason)

    def _run(self, ctrl: Ros2UgvControllerBase, goal: Any) -> FinishGoal:
        """Enter target AP mode, arm, and run until the core finishes the goal."""
        try:
            snap = self._snapshot()
            with self._lock:
                effects = self._core.start(snap, target_mode=ctrl.target_mode)
            finished = self._apply_effects(effects)
            while finished is None and rclpy.ok():
                done = False
                with self._lock:
                    driving = self._core.phase is UgvPhase.DRIVE
                if driving:
                    sample = ctrl.step()
                    done = sample.done
                    ctrl.publish_feedback(goal)
                snap = self._snapshot(cancel=goal.is_cancel_requested, drive_done=done)
                with self._lock:
                    effects = self._core.tick(snap)
                    arming = self._core.phase is UgvPhase.ARM
                finished = self._apply_effects(effects)
                if finished is None:
                    self.sleep(0.2 if arming else self.step_period_s())
            if finished is None:
                snap = self._snapshot()
                with self._lock:
                    effects = self._core.force_abort("shutdown", snap)
                finished = self._apply_effects(effects)
        except Exception as exc:
            self.get_logger().error(f"goal failed: {exc}")
            snap = self._snapshot()
            with self._lock:
                effects = self._core.force_abort(str(exc), snap)
            return self._apply_effects(effects) or FinishGoal(GoalOutcome.ABORT, str(exc))
        return finished or FinishGoal(GoalOutcome.ABORT, "shutdown")

    def _snapshot(self, *, cancel: bool = False, drive_done: bool = False) -> UgvSnapshot:
        return UgvSnapshot(
            now_s=self.now_s(),
            connected=self.ugv.is_connected(),
            armed=self.ugv.is_armed(),
            mode=self.ugv.mode(),
            battery_low=self.battery_low(),
            disarm_pending=self.disarm.pending(),
            cancel=cancel,
            drive_done=drive_done,
        )

    def _apply_effects(self, effects: list[Effect]) -> FinishGoal | None:
        """Run the core's effects in order. Call without ``self._lock``.

        Returns the batch's FinishGoal. A failure inside a finishing batch stops
        the batch and aborts with the error appended to the reason.
        """
        finish = next((e for e in effects if isinstance(e, FinishGoal)), None)
        try:
            for effect in effects:
                self._dispatch(effect)
        except Exception as exc:
            if finish is None:
                raise
            self.get_logger().error(f"teardown failed: {exc}")
            return FinishGoal(GoalOutcome.ABORT, f"{finish.reason}; teardown failed: {exc}")
        return finish

    def _dispatch(self, effect: Effect) -> None:
        match effect:
            case StopDrive():
                self.ugv.release_manual_control()
            case ClearDriveDebug():
                self.controller.clear_debug()
            case CommandMode(mode=mode):
                self.ugv.command_mode(mode)
            case CommandArm(arm=arm):
                self.ugv.command_arm(arm)
            case ScheduleDisarm():
                self.disarm.schedule()
            case CancelDisarm():
                self.disarm.cancel()
            case Log(level="info", message=message):
                self.get_logger().info(message)
            case Log(level="warning", message=message):
                self.get_logger().warning(message)
            case FinishGoal():
                pass
            case _:
                raise TypeError(f"unexpected effect {effect!r}")


def main() -> None:
    """Run the UGV goal server."""
    rclpy.init()
    node = UgvGoalServer()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
