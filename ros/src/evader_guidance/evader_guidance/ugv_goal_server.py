#!/usr/bin/env python
"""Rover goal server: one DriveTrajectory at a time.

Startup cancels a pending disarm and arms through MAVROS. Taking the operator
control latch also arms a connected, healthy rover (and retries on health ticks).
The run loop plays the playback schedule on latched ``/ugv/drive_ff``. Teardown
resets to neutral drive and disarms after a short delay unless a new goal is
accepted or the operator holds the latch. A disconnected ``/ugv/mavros`` link
fails the arm or disarm and returns.
"""

from __future__ import annotations

import contextlib
import math
from typing import Any

import rclpy
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from evader_guidance.goal_server_base import GoalServerBase as _Base
from evader_guidance.goal_server_base import Outcome, Step, Stop, finish_action
from evader_guidance.mavros_core import VehicleMavrosClient
from evader_guidance.ugv_controller import Ros2UgvController
from evader_interfaces.action import DriveTrajectory
from evader_py.guidance.playback import (
    DriveCommand,
    WaypointPlayback,
    playback_params,
)
from evader_py.vehicles.rover import RoverParams

_LATCH = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class UgvGoalServer(_Base):
    """Play a DriveTrajectory as latched steer and throttle."""

    def __init__(self) -> None:
        """Create the drive publisher, the MAVROS clients, and the action server."""
        super().__init__("ugv_goal_server", "/operator/ugv_control_latch")
        self.declare_parameter("mavros_ns", "/ugv/mavros")
        self.declare_parameter("peer_mavros_ns", "/uav/mavros")
        self.declare_parameter("arm_timeout_s", 30.0)
        self.declare_parameter("mode_timeout_s", 10.0)
        self.declare_parameter("battery_low_fraction", Parameter.Type.DOUBLE)
        # Bring-up placeholder. Not a measured post-goal disarm delay.
        self.declare_parameter("disarm_delay_s", 2.0)
        cb = self.callback_group
        arm_s = float(self.get_parameter("arm_timeout_s").value)
        mode_s = float(self.get_parameter("mode_timeout_s").value)
        self.ugv = VehicleMavrosClient(
            self,
            str(self.get_parameter("mavros_ns").value),
            arm_s,
            mode_s,
            None,
            callback_group=cb,
        )
        self.uav = VehicleMavrosClient(
            self,
            str(self.get_parameter("peer_mavros_ns").value),
            arm_s,
            mode_s,
            None,
            callback_group=cb,
        )
        self._batteries = [("uav", self.uav), ("ugv", self.ugv)]
        self.controller = Ros2UgvController(self)
        self._playback: WaypointPlayback | None = None
        self._last_cmd: DriveCommand | None = None
        self._pose: tuple[float, float, float] | None = None
        self._disarm_timer = None
        self._disarm_gen = 0
        self._driving = False
        self._drive_params: RoverParams | None = None
        self.create_subscription(
            Odometry,
            "/ugv/odom",
            self._on_odom,
            10,
            callback_group=cb,
        )
        self.create_subscription(
            String, "/ugv/robot_description", self._on_description, _LATCH, callback_group=cb
        )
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
        why = self.apply_battery_fraction()
        if why:
            self.get_logger().warning(f"{why}; goals are rejected until it is set")

    def _on_description(self, msg: String) -> None:
        """Take the schedule's top speed and steer limit from the active rover's URDF."""
        try:
            params = playback_params(msg.data)
        except (ValueError, KeyError) as exc:
            self._drive_params = None
            self.get_logger().error(f"/ugv/robot_description has no drive limits: {exc}")
            return
        self._drive_params = params
        self.get_logger().info(
            f"drive limits top_speed_mps={params.top_speed_mps:g} "
            f"max_steer_rad={params.max_steer_rad:g}"
        )

    def _on_odom(self, msg: Odometry) -> None:
        """Record the rover's latest ENU pose ``(x, y, yaw_rad)`` from ``/ugv/odom``."""
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._pose = (float(p.x), float(p.y), float(yaw))

    def reset(self) -> None:
        """Return to a clean, neutral drive state and cancel any pending disarm."""
        self._driving = False
        self._last_cmd = None
        self.controller.publish(False, 0.0, 0.0)
        self.controller.clear_debug()
        self._disarm_gen += 1
        self._cancel_disarm_timer()

    def on_latch_changed(self, held: bool) -> None:
        """Arm on operator latch when healthy; schedule disarm on release when idle."""
        if held:
            self._disarm_gen += 1
            self._cancel_disarm_timer()
            if self.ugv.is_connected() and not self.ugv.is_armed() and self.battery_which() is None:
                self.ugv.command_arm(True)
        elif not self.is_busy():
            self._schedule_disarm()

    def on_health_tick(self) -> None:
        """Retry arming while latched; schedule disarm when armed and idle."""
        if not self.ugv.is_connected():
            return
        if self.operator_latch():
            if not self.ugv.is_armed() and self.battery_which() is None:
                self.ugv.command_arm(True)
            return
        if self.ugv.is_armed() and not self.is_busy() and self._disarm_timer is None:
            self._schedule_disarm()

    def on_admit(self) -> None:
        """Drop a post-goal disarm so the new trajectory can arm."""
        self._disarm_gen += 1
        self._cancel_disarm_timer()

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

    def _on_goal(self, goal: DriveTrajectory.Goal) -> GoalResponse:
        why = self.apply_battery_fraction()
        if why is None and self._drive_params is None:
            why = "no rover drive limits: /ugv/robot_description not received"
        if why is None and self._pose is None:
            why = "no rover pose: /ugv/odom not received"
        if why is None:
            try:
                WaypointPlayback(goal.x, goal.y, goal.v, self._drive_params)
            except ValueError as exc:
                why = str(exc)
        return self.respond(why is None, why or "", goal="DriveTrajectory")

    def _execute(self, goal: Any) -> DriveTrajectory.Result:
        try:
            self._playback = WaypointPlayback(
                goal.request.x,
                goal.request.y,
                goal.request.v,
                self._drive_params,
            )
        except ValueError as exc:
            result = DriveTrajectory.Result()
            result.success, result.message = False, str(exc)
            goal.abort()
            self.release()
            return result
        stop = self.run(
            goal,
            startup=self._startup,
            step=lambda: self._step(goal),
            teardown=self._teardown,
            feedback=self._feedback,
        )
        return finish_action(goal, DriveTrajectory.Result(), stop.outcome, stop.reason)

    def _startup(self, goal: Any) -> Stop | None:
        self._driving = False
        self._disarm_gen += 1
        self._cancel_disarm_timer()
        if not self.ugv.is_connected():
            self.get_logger().warning(f"{self.ugv.namespace} disconnected; arm refused")
            return Stop(Outcome.ABORT, "ugv arm failed")
        end = self.now_s() + self.ugv.arm_timeout_s
        next_cmd = 0.0
        while rclpy.ok():
            stop = self.poll(goal)
            if stop is not None:
                return stop
            if self.ugv.is_armed():
                break
            if self.now_s() > end or not self.ugv.is_connected():
                return Stop(Outcome.ABORT, "ugv arm failed")
            if self.now_s() >= next_cmd:
                self.ugv.command_arm(True)
                next_cmd = self.now_s() + 0.5
            self.sleep(0.2)
        self._driving = True
        return None

    def _step(self, _goal: Any) -> Step:
        if self._playback is None or self._pose is None:
            return Step(done=True, phase="DRIVE")
        x, y, yaw = self._pose
        cmd = self.controller.step_feedback(self._playback, x, y, yaw)
        self._last_cmd = cmd
        return Step(done=cmd is None, phase="DRIVE")

    def _teardown(self, outcome: Any, reason: str) -> str:
        self.reset()
        if not self.operator_latch():
            self._schedule_disarm()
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

    def _schedule_disarm(self) -> None:
        self._cancel_disarm_timer()
        self._disarm_gen += 1
        gen = self._disarm_gen
        delay = float(self.get_parameter("disarm_delay_s").value)
        # A zero period spins the executor and can fire before release() drops the slot.
        period = delay if delay > 0.0 else self.step_period_s()
        self._disarm_timer = self.create_timer(
            period, lambda: self._on_disarm(gen), callback_group=self.callback_group
        )

    def _on_disarm(self, gen: int) -> None:
        """Disarm after the delay unless a newer goal already claimed the slot."""
        self._cancel_disarm_timer()
        with self._lock:
            # The lock is not reentrant, so this reads the slot directly.
            if gen != self._disarm_gen or self._busy or self._latch:
                return
        if not self.ugv.disarm():
            self.get_logger().warning("ugv disarm did not complete")

    def _cancel_disarm_timer(self) -> None:
        timer = self._disarm_timer
        self._disarm_timer = None
        if timer is not None:
            timer.cancel()

    def destroy_node(self) -> bool:
        """Neutral the drive command and drop a pending disarm before the node exits."""
        self._cancel_disarm_timer()
        with contextlib.suppress(Exception):
            self.controller.publish(False, 0.0, 0.0)
        return super().destroy_node()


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
