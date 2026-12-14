#!/usr/bin/env python
"""Rover goal server: one DriveTrajectory at a time.

Startup cancels a pending disarm and arms through MAVROS. The same arm runs when
the operator holds Rover's rudder-arm corner (throttle in the trim dead zone,
steering full right), because the sim rover leaves stick arming off. The run loop
plays the playback schedule on latched ``/ugv/drive_ff``. Teardown publishes
neutral drive immediately and disarms after a short delay unless a new goal is
accepted first. A disconnected ``/ugv/mavros`` link fails the arm or disarm and
returns. The left stick corner does not disarm.
"""

from __future__ import annotations

import contextlib
from typing import Any

import rclpy
from mavros_msgs.msg import RCIn
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from evader_guidance.goal_server_base import GoalServerBase as _Base
from evader_guidance.goal_server_base import Outcome, Step, Stop, finish_action
from evader_guidance.mavros_core import VehicleMavrosClient
from evader_interfaces.action import DriveTrajectory
from evader_interfaces.msg import RoverDriveCommand
from evader_py.estimation.rc_mapping import RUDDER_ARM_HOLD_S, RcChannel, rudder_arm_corner
from evader_py.guidance.playback import DriveSegment, playback_schedule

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
        # No defaults: the field rover's RC calibration is unmeasured. Sim sets the SITL map.
        self.declare_parameter("steer_channel", Parameter.Type.INTEGER)
        self.declare_parameter("throttle_channel", Parameter.Type.INTEGER)
        self.declare_parameter("steer_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("throttle_rc", Parameter.Type.INTEGER_ARRAY)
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
        self._pub = self.create_publisher(RoverDriveCommand, "/ugv/drive_ff", _LATCH)
        self._segments: list[DriveSegment] = []
        self._index = 0
        self._seg_t0 = 0.0
        self._disarm_timer = None
        self._disarm_gen = 0
        self._driving = False
        self._arm_hold_t0: float | None = None
        self._rc: tuple[int, int, RcChannel, RcChannel] | None = None
        self.create_subscription(
            RCIn, f"{self.ugv.namespace}/rc/in", self._on_rc, 10, callback_group=cb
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
        self._publish(False, 0.0, 0.0)

    def _on_rc(self, msg: RCIn) -> None:
        """Arm when the rudder-arm corner has been held. The left corner does not disarm."""
        channels = self._rc_channels()
        if channels is None:
            return
        steer_ch, throttle_ch, steer, throttle = channels
        if len(msg.channels) < max(steer_ch, throttle_ch):
            return
        corner = rudder_arm_corner(
            msg.channels[steer_ch - 1], msg.channels[throttle_ch - 1], steer, throttle
        )
        if not corner:
            self._arm_hold_t0 = None
            return
        if self.ugv.is_armed() or not self.ugv.is_connected():
            self._arm_hold_t0 = None
            return
        now = self.now_s()
        if self._arm_hold_t0 is None:
            self._arm_hold_t0 = now
            return
        if now - self._arm_hold_t0 < RUDDER_ARM_HOLD_S:
            return
        self.ugv.command_arm(True)

    def _rc_channels(self) -> tuple[int, int, RcChannel, RcChannel] | None:
        """Steer and throttle calibration, or None until those parameters are set."""
        if self._rc is not None:
            return self._rc
        from rclpy.exceptions import ParameterUninitializedException

        try:
            steer_ch = int(self.get_parameter("steer_channel").value)
            throttle_ch = int(self.get_parameter("throttle_channel").value)
            steer_rc = [int(value) for value in self.get_parameter("steer_rc").value]
            throttle_rc = [int(value) for value in self.get_parameter("throttle_rc").value]
        except (ParameterUninitializedException, TypeError, ValueError):
            return None
        if len(steer_rc) != 4 or len(throttle_rc) != 4:
            return None
        if steer_ch < 1 or throttle_ch < 1:
            return None
        try:
            self._rc = (
                steer_ch,
                throttle_ch,
                RcChannel(*steer_rc),
                RcChannel(*throttle_rc),
            )
        except (TypeError, ValueError):
            return None
        return self._rc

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
        why = self._apply_fraction()
        if why is None:
            try:
                playback_schedule(goal.x, goal.y, goal.v, goal.initial_course_rad)
            except ValueError as exc:
                why = str(exc)
        return self.respond(why is None, why or "", goal="DriveTrajectory")

    def _execute(self, goal: Any) -> DriveTrajectory.Result:
        try:
            self._segments = playback_schedule(
                goal.request.x,
                goal.request.y,
                goal.request.v,
                goal.request.initial_course_rad,
            )
        except ValueError as exc:
            result = DriveTrajectory.Result()
            result.success, result.message = False, str(exc)
            goal.abort()
            self.release()
            return result
        self._index = 0
        self._seg_t0 = 0.0
        stop = self.run(
            goal,
            startup=self._startup,
            step=self._step,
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
        self._index = 0
        self._seg_t0 = self.now_s()
        return None

    def _step(self, _goal: Any) -> Step:
        if self._index >= len(self._segments):
            return Step(done=True, phase="DRIVE")
        seg = self._segments[self._index]
        self._publish(True, seg.steer, seg.throttle)
        if self.now_s() - self._seg_t0 >= seg.duration_s:
            self._index += 1
            self._seg_t0 = self.now_s()
        done = self._index >= len(self._segments)
        return Step(done=done, phase="DRIVE")

    def _teardown(self, _outcome: Any, reason: str) -> str:
        self._driving = False
        self._publish(False, 0.0, 0.0)
        self._schedule_disarm()
        return reason

    def _feedback(self, goal: Any, _sample: Step) -> None:
        if self._index >= len(self._segments):
            return
        seg = self._segments[self._index]
        goal.publish_feedback(
            DriveTrajectory.Feedback(
                index=seg.index,
                course_rad=seg.course_rad,
                speed_mps=seg.speed_mps,
                steer=seg.steer,
                throttle=seg.throttle,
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
            if gen != self._disarm_gen or self._busy:
                return
        if not self.ugv.disarm():
            self.get_logger().warning("ugv disarm did not complete")

    def _cancel_disarm_timer(self) -> None:
        timer = self._disarm_timer
        self._disarm_timer = None
        if timer is not None:
            timer.cancel()

    def _publish(self, active: bool, steer: float, throttle: float) -> None:
        msg = RoverDriveCommand()
        header = getattr(msg, "header", None)
        if header is not None:
            header.stamp = self.get_clock().now().to_msg()
        msg.active = active
        msg.steer = float(steer)
        msg.throttle = float(throttle)
        self._pub.publish(msg)

    def _apply_fraction(self) -> str | None:
        from rclpy.exceptions import ParameterUninitializedException

        try:
            value = self.get_parameter("battery_low_fraction").value
        except ParameterUninitializedException:
            return "battery_low_fraction must be in (0, 1]"
        if value is None or not (0.0 < float(value) <= 1.0):
            return "battery_low_fraction must be in (0, 1]"
        fraction = float(value)
        for _name, client in self._batteries:
            client.set_battery_fraction(fraction)
        return None

    def destroy_node(self) -> bool:
        """Neutral the drive command and drop a pending disarm before the node exits."""
        self._cancel_disarm_timer()
        with contextlib.suppress(Exception):
            self._publish(False, 0.0, 0.0)
        return super().destroy_node()


def main() -> None:
    """Run the UGV goal server."""
    rclpy.init()
    node = UgvGoalServer()
    executor = MultiThreadedExecutor(num_threads=4)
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
