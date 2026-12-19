#!/usr/bin/env python
"""Rover goal server: one DriveTrajectory at a time.

Startup cancels a pending disarm and arms through MAVROS. Taking the operator
control latch also arms a connected, healthy rover (and retries on health ticks).
The run loop steps the waypoint playback on the rover pose and publishes latched
``/ugv/drive_ff``. Teardown resets to neutral drive and disarms after a short
delay unless a new goal is accepted or the operator holds the latch. A
disconnected ``/ugv/mavros`` link fails the arm or disarm and returns.
``~/low_power`` aborts the running trajectory, or with none running sets neutral
drive and disarms.
"""

from __future__ import annotations

import contextlib
from typing import Any

import rclpy
from evader_description.node import VehicleDescription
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
    PublishDriveFF,
    ScheduleDisarm,
    UgvGoalCore,
    UgvPhase,
    UgvSnapshot,
)
from evader_py.guidance.playback import DriveCommand, KTurnController
from evader_ros.mavros import DelayedDisarm, VehicleMavrosClient


class UgvGoalServer(_Base):
    """Play a DriveTrajectory as latched steer and throttle."""

    def __init__(self) -> None:
        """Create the MAVROS client, rover inputs, drive publisher, and the action server."""
        super().__init__(
            "ugv_goal_server", "/operator/ugv_control_latch", "/uav/goal_server/low_power"
        )
        self.declare_parameter("mavros_ns", "/ugv/mavros")
        self.declare_parameter("arm_timeout_s", 30.0)
        self.declare_parameter("mode_timeout_s", 10.0)
        # Bring-up placeholder. Not a measured post-goal disarm delay.
        self.declare_parameter("disarm_delay_s", 2.0)
        robot = str(self.declare_parameter("robot", "").value)
        self.description = (
            VehicleDescription(self, robot, models=("rover", "beacon")) if robot else None
        )
        cb = self.callback_group
        self.ugv = VehicleMavrosClient(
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
        self._playback: KTurnController | None = None
        self._last_cmd: DriveCommand | None = None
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
        self.controller.publish(False, 0.0, 0.0)

    # Slot, latch, and health. The core owns the state; effects run outside the lock.

    def goal_phase(self) -> str:
        """DRIVE while a segment is playing, otherwise idle."""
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
        """Neutral the drive command and drop a pending disarm before the node exits."""
        self.disarm.cancel()
        with contextlib.suppress(Exception):
            self.controller.publish(False, 0.0, 0.0)
        return super().destroy_node()

    # Goal.

    def _on_goal(self, goal: DriveTrajectory.Goal) -> GoalResponse:
        why = self.inputs.not_ready()
        if why is None and isinstance(plan := self._plan(goal), str):
            why = plan
        with self._lock:
            error, effects = self._core.on_goal(
                valid=why is None, why=why or "", name="DriveTrajectory"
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

    def _execute(self, goal: Any) -> DriveTrajectory.Result:
        plan = self._plan(goal.request)
        if isinstance(plan, str):
            self.release()
            return finish_action(goal, DriveTrajectory.Result(), GoalOutcome.ABORT, plan)
        self._playback = plan
        finished = self._run(goal)
        self._last_cmd = None
        return finish_action(goal, DriveTrajectory.Result(), finished.outcome, finished.reason)

    def _run(self, goal: Any) -> FinishGoal:
        """Arm, then step the playback until the core finishes the goal."""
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
        pose = self.inputs.pose
        if self._playback is None or pose is None:
            return ActionStep(done=True, phase="DRIVE")
        self._last_cmd = self.controller.step_feedback(self._playback, *pose)
        return ActionStep(done=self._last_cmd is None, phase="DRIVE")

    def _feedback(self, goal: Any) -> None:
        cmd = self._last_cmd
        if cmd is None:
            return
        goal.publish_feedback(
            DriveTrajectory.Feedback(
                index=cmd.index,
                course_rad=cmd.course_rad,
                speed_mps=cmd.speed_mps,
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
            case PublishDriveFF(active=active, steer=steer, throttle=throttle):
                self.controller.publish(active, steer, throttle)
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

    def _plan(self, req: Any) -> KTurnController | str:
        """The trajectory's playback, or why it cannot be built."""
        try:
            return KTurnController(req.x, req.y, req.v, self.inputs.drive_params)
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
