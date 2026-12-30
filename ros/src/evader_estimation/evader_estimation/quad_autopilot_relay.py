#!/usr/bin/env python
"""Quad command adapter: converts /uav/mavros/rc/out to body-frame TwistStamped.

Preserves ``rc_out.header.stamp`` directly on the outgoing ``TwistStamped``.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import rclpy
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import RCOut
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from evader_py.vehicles.quad_rc_mapping import RcChannel, manual_command

if TYPE_CHECKING:
    from builtin_interfaces.msg import Time as StampMsg


def _stamp_ns(stamp: StampMsg) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class QuadCmdAdapter(Node):
    """Maps ArduCopter manual RC output to a continuous body-frame TwistStamped stream.

    Subscribes with ``qos_profile_sensor_data`` and executes non-blocking in the callback.
    All channel index (1-based), ``*_rc`` (5-element ``RcChannel`` calibration), and max
    speed/rate parameters are required.

    Special cases & errors:
        * ``RcChannel`` raises ``TypeError`` on wrong array length and ``ValueError`` if
          calibration bounds are invalid (``minimum < trim < maximum``, ``dead_zone >= 0``).
        * Non-monotonic ``rc_out.header.stamp`` values are dropped (warning throttled 5 s).
        * Out-of-range 1-based channel indices silently drop the message.
    """

    def __init__(self, **node_kwargs: object) -> None:
        """Initialize parameters, publisher, and RC output subscription."""
        super().__init__("quad_autopilot_relay", **node_kwargs)
        self.declare_parameter("rc_out_topic", "/uav/mavros/rc/out")
        self.declare_parameter("cmd_vel_topic", "/uav/cmd_vel")
        self.declare_parameter("frame_id", "uav/base_link")
        self.declare_parameter("roll_channel", Parameter.Type.INTEGER)
        self.declare_parameter("pitch_channel", Parameter.Type.INTEGER)
        self.declare_parameter("throttle_channel", Parameter.Type.INTEGER)
        self.declare_parameter("yaw_channel", Parameter.Type.INTEGER)
        self.declare_parameter("roll_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("pitch_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("throttle_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("yaw_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("max_xy_speed_mps", Parameter.Type.DOUBLE)
        self.declare_parameter("max_z_speed_mps", Parameter.Type.DOUBLE)
        self.declare_parameter("max_yaw_rate_rps", Parameter.Type.DOUBLE)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self._frame_id = str(p("frame_id"))
        self._roll_ch = int(p("roll_channel"))
        self._pitch_ch = int(p("pitch_channel"))
        self._throttle_ch = int(p("throttle_channel"))
        self._yaw_ch = int(p("yaw_channel"))
        self._roll_rc = RcChannel(*p("roll_rc"))
        self._pitch_rc = RcChannel(*p("pitch_rc"))
        self._throttle_rc = RcChannel(*p("throttle_rc"))
        self._yaw_rc = RcChannel(*p("yaw_rc"))
        self._max_xy = float(p("max_xy_speed_mps"))
        self._max_z = float(p("max_z_speed_mps"))
        self._max_yaw = float(p("max_yaw_rate_rps"))
        self._last_stamp_ns: int | None = None

        self._pub = self.create_publisher(TwistStamped, str(p("cmd_vel_topic")), 10)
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

        channels = (self._roll_ch, self._pitch_ch, self._throttle_ch, self._yaw_ch)
        if max(channels) > len(msg.channels) or min(channels) < 1:
            return
        roll_s, pitch_s, throttle_s, yaw_s = manual_command(
            msg.channels[self._roll_ch - 1],
            msg.channels[self._pitch_ch - 1],
            msg.channels[self._throttle_ch - 1],
            msg.channels[self._yaw_ch - 1],
            self._roll_rc,
            self._pitch_rc,
            self._throttle_rc,
            self._yaw_rc,
        )

        out = TwistStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self._frame_id
        out.twist.linear.x = float(self._max_xy * pitch_s)
        out.twist.linear.y = float(self._max_xy * roll_s)
        out.twist.linear.z = float(self._max_z * throttle_s)
        out.twist.angular.z = float(self._max_yaw * yaw_s)
        self._pub.publish(out)


def main(args: list[str] | None = None) -> None:
    """Entry point for the ``quad_autopilot_relay`` node."""
    rclpy.init(args=args)
    node = QuadCmdAdapter()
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
