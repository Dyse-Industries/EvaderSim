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

from evader_guidance.goal_server_base import GoalOutcome, GoalStopReason, Step, every, finish_action
from evader_guidance.goal_server_base import GoalServerBase as _Base
from evader_guidance.ugv_controller import Ros2UgvController, RoverInputs
from evader_interfaces.action import DriveTrajectory
from evader_py.guidance.playback import DriveCommand, WaypointPlayback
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
        self._playback: WaypointPlayback | None = None
        self._last_cmd: DriveCommand | None = None
        self._driving = False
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

    # Hooks.

    def on_latch_changed(self, held: bool) -> None:
        """Arm on operator latch when healthy; schedule disarm on release when idle."""
        if held:
            self.disarm.cancel()
            self._arm_if_healthy()
        elif not self.is_busy():
            self.disarm.schedule()

    def on_health_tick(self) -> None:
        """Retry arming while latched; schedule disarm when armed and idle."""
        if not self.ugv.is_connected():
            return
        if self.operator_latch():
            self._arm_if_healthy()
        elif self.ugv.is_armed() and not self.is_busy() and not self.disarm.pending():
            self.disarm.schedule()

    def low_power(self, res: Any) -> Any:
        """With no goal running: neutral drive and disarm."""
        self.controller.publish(False, 0.0, 0.0)
        self.disarm.cancel()
        self.ugv.command_arm(False)
        res.success, res.message = True, "neutral, disarm sent"
        return res

    def on_admit(self) -> None:
        """Drop a post-goal disarm so the new trajectory can arm."""
        self.disarm.cancel()

    def vehicle_lost(self) -> str | None:
        """The rover disarmed while a segment was playing."""
        if self._driving and not self.ugv.is_armed():
            return "ugv disarmed"
        return None

    def vehicle_connected(self) -> bool:
        """The rover MAVROS link."""
        return self.ugv.is_connected()

    def goal_phase(self) -> str:
        """DRIVE while a segment is playing, otherwise idle."""
        return "DRIVE" if self._driving else "idle"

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

    # Goal stages.

    def _on_goal(self, goal: DriveTrajectory.Goal) -> GoalResponse:
        why = self.inputs.not_ready()
        if why is None and isinstance(plan := self._plan(goal), str):
            why = plan
        return self.respond(why is None, why or "", goal="DriveTrajectory")

    def _execute(self, goal: Any) -> DriveTrajectory.Result:
        plan = self._plan(goal.request)
        if isinstance(plan, str):
            result = finish_action(goal, DriveTrajectory.Result(), GoalOutcome.ABORT, plan)
            self.release()
            return result
        self._playback = plan
        stop = self.run(
            goal,
            startup=self._startup,
            step=self._step,
            teardown=self._teardown,
            feedback=self._feedback,
        )
        return finish_action(goal, DriveTrajectory.Result(), stop.outcome, stop.reason)

    def _startup(self, goal: Any) -> GoalStopReason | None:
        self._driving = False
        self.disarm.cancel()
        if not self.ugv.is_connected():
            self.get_logger().warning(f"{self.ugv.namespace} disconnected; arm refused")
            return GoalStopReason(GoalOutcome.ABORT, "ugv arm failed")
        stop = self.wait_for(
            goal,
            self.ugv.is_armed,
            timeout_s=self.ugv.arm_timeout_s,
            period_s=0.2,
            fail_reason="ugv arm failed",
            give_up=lambda: not self.ugv.is_connected(),
            tick=every(0.5, self.now_s, lambda: self.ugv.command_arm(True)),
        )
        self._driving = stop is None
        return stop

    def _step(self) -> Step:
        pose = self.inputs.pose
        if self._playback is None or pose is None:
            return Step(done=True, phase="DRIVE")
        self._last_cmd = self.controller.step_feedback(self._playback, *pose)
        return Step(done=self._last_cmd is None, phase="DRIVE")

    def _teardown(self, _outcome: GoalOutcome, reason: str) -> str:
        self._driving = False
        self._last_cmd = None
        self.controller.publish(False, 0.0, 0.0)
        self.controller.clear_debug()
        if self.operator_latch():
            self.disarm.cancel()
        else:
            self.disarm.schedule()
        return reason

    def _feedback(self, goal: Any, _sample: Step) -> None:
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

    def _arm_if_healthy(self) -> None:
        if self.ugv.is_connected() and not self.ugv.is_armed() and not self.battery_low():
            self.ugv.command_arm(True)

    def _plan(self, req: Any) -> WaypointPlayback | str:
        """The trajectory's playback, or why it cannot be built."""
        try:
            return WaypointPlayback(req.x, req.y, req.v, self.inputs.drive_params)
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
