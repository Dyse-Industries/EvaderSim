#!/usr/bin/env python
"""Rover goal server: shared model-based iLQR planner driving ArduRover MANUAL via MAVROS.

Startup cancels a pending disarm and arms through MAVROS. Taking the operator
control latch also arms a connected, healthy rover (and retries on health ticks).
The run loop plans a rover-feasible trajectory with ``RoverPlanner``, tracks it
closed-loop on ``/ugv/odom``, and sends ``MANUAL_CONTROL`` steer and throttle to
ArduRover in ``MANUAL`` mode. Teardown releases manual control and disarms after
a short delay unless a new goal is accepted or the operator holds the latch.
"""

from __future__ import annotations

import contextlib
from typing import Any

import rclpy
from evader_description.node import VehicleDescription
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

from evader_guidance.goal_server_base import ActionStep, GoalOutcome, finish_action
from evader_guidance.goal_server_base import GoalServerBase as _Base
from evader_guidance.ugv_controller import Ros2UgvController, RoverInputs
from evader_interfaces.action import DriveTrajectory
from evader_py.guidance.goal_core import (
    CancelDisarm,
    ClearDriveDebug,
    CommandArm,
    Effect,
    FinishGoal,
    Log,
    ScheduleDisarm,
    StopDrive,
    UgvGoalCore,
    UgvPhase,
    UgvSnapshot,
)
from evader_py.guidance.ilqr import (
    IlqrConfig,
    PlanStepCommand,
    PlanTracker,
    RoverPlanner,
    TrajectoryPlan,
)
from evader_ros.mavros import DelayedDisarm, UgvMavrosClient


class UgvGoalServer(_Base):
    """Plan and track rover trajectories using ArduRover MANUAL mode via MAVROS ``manual_control``."""

    def __init__(self, **node_kwargs: object) -> None:
        """Create the MAVROS client, shared rover planner, inputs, and action server."""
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
        robot = str(self.declare_parameter("robot", "").value)
        self.description = (
            VehicleDescription(self, robot, models=("rover", "beacon")) if robot else None
        )
        cb = self.callback_group
        self.ugv = UgvMavrosClient(
            self,
            str(self.get_parameter("mavros_ns").value),
            float(self.get_parameter("arm_timeout_s").value),
            float(self.get_parameter("mode_timeout_s").value),
            callback_group=cb,
        )
        self.battery = self.ugv.battery
        self.planner = RoverPlanner(config=self._ilqr_config)
        self.inputs = RoverInputs(
            self,
            cb,
            on_rover=self.planner.update_params,
        )
        self.controller = Ros2UgvController(self)
        self.disarm = DelayedDisarm(
            self,
            self.ugv,
            delay_s=lambda: float(self.get_parameter("disarm_delay_s").value),
            blocked=lambda: self.is_busy() or self.operator_latch(),
            callback_group=cb,
        )
        self._pending_plan: TrajectoryPlan | None = None
        self._tracker: PlanTracker | None = None
        self._last_cmd: PlanStepCommand | None = None
        self._last_step_s: float | None = None
        self._core = UgvGoalCore(self.ugv.arm_timeout_s, self.ugv.namespace)
        ActionServer(
            self,
            DriveTrajectory,
            "~/drive_trajectory",
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=cb,
        )
        self.add_on_set_parameters_callback(self._on_parameters)

    def _build_ilqr_config(self, overrides: dict[str, object] | None = None) -> IlqrConfig:
        """Build a validated ``IlqrConfig`` from declared ``ilqr.*`` ROS parameters."""
        ov = overrides or {}
        kwargs: dict[str, float | int] = {}
        for name, default in self._ilqr_defaults.items():
            raw = ov[name] if name in ov else self.get_parameter(f"ilqr.{name}").value
            kwargs[name] = int(raw) if isinstance(default, int) else float(raw)
        return IlqrConfig(**kwargs)  # type: ignore[arg-type]

    def _on_parameters(self, params: list[Any]) -> SetParametersResult:
        """Validate and atomically apply ``ilqr.*`` ROS parameter updates."""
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
            self.planner.update_config(cfg)
            if self._tracker is not None:
                self._tracker.update_config(cfg)
        return SetParametersResult(successful=True)

    # Slot, latch, and health. The core owns the state; effects run outside the lock.

    def goal_phase(self) -> str:
        """DRIVE while a trajectory is running, otherwise idle."""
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
        """Rover arming on top of connection, goal status, and goal phase."""
        level, message, values = super().health_status()
        values["armed"] = self.ugv.is_armed()
        return level, message, values

    def destroy_node(self) -> bool:
        """Release manual control and drop a pending disarm before the node exits."""
        self.disarm.cancel()
        with contextlib.suppress(Exception):
            self.ugv.release_manual_control()
        return super().destroy_node()

    # Goal.

    def _on_goal(self, goal: DriveTrajectory.Goal) -> GoalResponse:
        why = self.inputs.not_ready()
        plan: TrajectoryPlan | str | None = None
        if why is None:
            plan = self._plan_waypoints(goal)
            if isinstance(plan, str):
                why = plan
        with self._lock:
            error, effects = self._core.on_goal(
                valid=why is None, why=why or "", name="DriveTrajectory"
            )
            if error is None and isinstance(plan, TrajectoryPlan):
                self._pending_plan = plan
        self._apply_effects(effects)
        if error is None:
            return GoalResponse.ACCEPT
        # Separate lines: rclpy records severity per call site and rejects a change.
        if why is None:
            self.get_logger().info(f"goal rejected: {error}")
        else:
            self.get_logger().error(f"goal rejected: {error}")
        return GoalResponse.REJECT

    def _execute(self, goal: Any) -> DriveTrajectory.Result:
        with self._lock:
            plan = self._pending_plan
            self._pending_plan = None
        if plan is None:
            built = self._plan_waypoints(goal.request)
            if isinstance(built, str):
                self.release()
                return finish_action(goal, DriveTrajectory.Result(), GoalOutcome.ABORT, built)
            plan = built
        with self._lock:
            cfg = self._ilqr_config
        self._tracker = PlanTracker(plan, config=cfg)
        self._last_step_s = None
        finished = self._run(goal)
        self._tracker = None
        self._last_cmd = None
        self._last_step_s = None
        return finish_action(goal, DriveTrajectory.Result(), finished.outcome, finished.reason)

    def _run(self, goal: Any) -> FinishGoal:
        """Arm, then track the planned trajectory until the core finishes the goal."""
        try:
            snap = self._snapshot()
            with self._lock:
                effects = self._core.start(snap)
            finished = self._apply_effects(effects)
            while finished is None and rclpy.ok():
                done = False
                with self._lock:
                    driving = self._core.phase is UgvPhase.DRIVE
                if driving:
                    sample = self._step()
                    done = sample.done
                    self._feedback(goal)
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

    def _step(self) -> ActionStep:
        if self._tracker is None:
            return ActionStep(done=True, phase="DRIVE")
        now_s = self.now_s()
        dt_s = (
            self.step_period_s()
            if self._last_step_s is None
            else max(0.0, now_s - self._last_step_s)
        )
        self._last_step_s = now_s
        if self.ugv.mode() != "MANUAL":
            self.ugv.command_mode("MANUAL")
        pose = self.inputs.pose
        if self.inputs.track_locked and pose is not None:
            odom_stamp = self.inputs.odom_stamp_s
            odom_age_s = 0.0 if odom_stamp is None else max(0.0, min(0.5, now_s - odom_stamp))
            lead_s = odom_age_s + self.step_period_s()
            with self._lock:
                cfg = self._ilqr_config
            allow_replan = (
                self.inputs.pos_std_m <= cfg.replan_max_pos_std_m
                and self.inputs.yaw_std_rad <= cfg.replan_max_yaw_std_rad
            )
            self._last_cmd = self._tracker.step(
                *pose,
                self.inputs.speed,
                dt_s=dt_s,
                lead_s=lead_s,
                allow_replan=allow_replan,
            )
        else:
            self._last_cmd = self._tracker.step_open_loop(dt_s)
        if self._last_cmd is None:
            self.controller.clear_debug()
            return ActionStep(done=True, phase="DRIVE")
        self.ugv.send_manual_control(self._last_cmd.steer, self._last_cmd.throttle)
        if pose is not None:
            self.controller.publish_debug(self._tracker, *pose, self._last_cmd)
        return ActionStep(done=False, phase="DRIVE")

    def _feedback(self, goal: Any) -> None:
        cmd = self._last_cmd
        if cmd is None:
            return
        goal.publish_feedback(
            DriveTrajectory.Feedback(
                index=cmd.index,
                course_rad=cmd.course_rad,
                speed_mps=cmd.vx_mps,
                steer=cmd.steer,
                throttle=cmd.throttle,
            )
        )

    def _snapshot(self, *, cancel: bool = False, drive_done: bool = False) -> UgvSnapshot:
        return UgvSnapshot(
            now_s=self.now_s(),
            connected=self.ugv.is_connected(),
            armed=self.ugv.is_armed(),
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

    def _plan_waypoints(self, req: Any) -> TrajectoryPlan | str:
        """Plan a trajectory through the request's waypoints using the shared planner."""
        x0 = self.inputs.initial_state()
        if x0 is None:
            return "no rover pose: /ugv/odom not received"
        try:
            return self.planner.plan_waypoints(x0, req.x, req.y, req.v)
        except ValueError as exc:
            return str(exc)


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
