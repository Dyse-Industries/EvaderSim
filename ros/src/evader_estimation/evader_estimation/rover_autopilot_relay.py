#!/usr/bin/env python
"""Rover command adapter: converts /ugv/mavros/rc/out to sticks and a body-frame TwistStamped.

Preserves ``rc_out.header.stamp`` directly on both outgoing messages so
downstream estimation sees the source timestamp without callback/DDS jitter.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import rclpy
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import RCOut
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from evader_interfaces.msg import RoverDriveCommand
from evader_py.guidance.planning_model import RoverPlanningModel
from evader_py.vehicles.rover_rc_mapping import RcChannel, manual_command

if TYPE_CHECKING:
    from builtin_interfaces.msg import Time as StampMsg


def _stamp_ns(stamp: StampMsg) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class RoverCmdAdapter(Node):
    """Maps ArduRover servo output to normalized sticks and a body-velocity TwistStamped stream.

    Subscribes with ``qos_profile_sensor_data`` and executes non-blocking in the callback.
    All channel index (1-based) and ``*_rc`` (5-element ``RcChannel`` calibration) parameters are
    required. The rover and terrain names come from ``/ugv/goal_server``.

    Special cases & errors:
        * ``RcChannel`` raises ``TypeError`` on wrong array length and ``ValueError`` if
          calibration bounds are invalid (``minimum < trim < maximum``, ``dead_zone >= 0``).
        * Non-monotonic ``rc_out.header.stamp`` values are dropped (warning throttled 5 s).
        * Out-of-range 1-based channel indices silently drop the message.
        * ``steering_reversed_when_reversing=False`` is passed to ``manual_command`` because
          ``rc/out`` is already flipped for reverse.
    """

    def __init__(self, **node_kwargs: object) -> None:
        """Initialize parameters, publisher, and RC output subscription."""
        super().__init__("rover_autopilot_relay", **node_kwargs)
        client = self.create_client(GetParameters, "/ugv/goal_server/get_parameters")
        client.wait_for_service(timeout_sec=10.0)
        reply = client.call_async(GetParameters.Request(names=["robot", "terrain"]))
        rclpy.spin_until_future_complete(self, reply, timeout_sec=10.0)
        if not reply.done():
            raise RuntimeError(
                "/ugv/goal_server did not answer, so the rover and terrain are unknown"
            )
        robot, terrain = (value.string_value for value in reply.result().values)
        self.declare_parameter("rc_out_topic", "/ugv/mavros/rc/out")
        self.declare_parameter("cmd_vel_topic", "/ugv/cmd_vel")
        self.declare_parameter("drive_topic", "/ugv/drive")
        self.declare_parameter("frame_id", "ugv/base_link")
        self.declare_parameter("steer_channel", Parameter.Type.INTEGER)
        self.declare_parameter("throttle_channel", Parameter.Type.INTEGER)
        self.declare_parameter("steer_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("throttle_rc", Parameter.Type.INTEGER_ARRAY)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self._frame_id = str(p("frame_id"))
        self._steer_ch = int(p("steer_channel"))
        self._throttle_ch = int(p("throttle_channel"))
        self._steer_rc = RcChannel(*p("steer_rc"))
        self._throttle_rc = RcChannel(*p("throttle_rc"))
        # The grip fraction limits planned speeds. The body velocity does not use it.
        self._rover = RoverPlanningModel.load(robot, terrain, grip_fraction=1.0)
        self._last_stamp_ns: int | None = None

        self._pub = self.create_publisher(TwistStamped, str(p("cmd_vel_topic")), 10)
        self._drive_pub = self.create_publisher(RoverDriveCommand, str(p("drive_topic")), 10)
        self._sub = self.create_subscription(
            RCOut, str(p("rc_out_topic")), self._on_rc_out, qos_profile_sensor_data
        )

    def _on_rc_out(self, msg: RCOut) -> None:
        t_ns = _stamp_ns(msg.header.stamp)
        if self._last_stamp_ns is not None and t_ns < self._last_stamp_ns:
            self.get_logger().warning(
                f"dropping non-monotonic rc/out stamp ({t_ns} < {self._last_stamp_ns})",
                throttle_duration_sec=5.0,
            )
            return
        self._last_stamp_ns = t_ns

        if (
            max(self._steer_ch, self._throttle_ch) > len(msg.channels)
            or min(self._steer_ch, self._throttle_ch) < 1
        ):
            return
        steer_stick, throttle_stick = manual_command(
            msg.channels[self._steer_ch - 1],
            msg.channels[self._throttle_ch - 1],
            self._steer_rc,
            self._throttle_rc,
            steering_reversed_when_reversing=False,  # rc/out is already flipped
        )
        drive = RoverDriveCommand(steer=float(steer_stick), throttle=float(throttle_stick))
        drive.header.stamp = msg.header.stamp
        drive.header.frame_id = self._frame_id
        self._drive_pub.publish(drive)

        vx, vy, wz = self._rover.body_velocity(steer_stick, throttle_stick)

        out = TwistStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self._frame_id
        out.twist.linear.x = float(vx)
        out.twist.linear.y = float(vy)
        out.twist.angular.z = float(wz)
        self._pub.publish(out)


def main(args: list[str] | None = None) -> None:
    """Entry point for the ``rover_autopilot_relay`` node."""
    rclpy.init(args=args)
    node = RoverCmdAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
