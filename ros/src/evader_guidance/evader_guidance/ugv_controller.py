"""Rover drive publisher. The goal loop calls it; it has no loop of its own."""

from __future__ import annotations

from collections.abc import Sequence

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from evader_interfaces.msg import RoverDriveCommand
from evader_py.guidance.playback import DriveSegment, active_segment

_LATCH = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class Ros2UgvController:
    """Owns latched ``/ugv/drive_ff``."""

    def __init__(self, node: Node) -> None:
        """Create the latched drive publisher."""
        self._node = node
        self._pub = node.create_publisher(RoverDriveCommand, "/ugv/drive_ff", _LATCH)

    def step_playback(self, schedule: Sequence[DriveSegment], t_s: float) -> bool:
        """Publish the segment covering ``t_s``. True past the end, and nothing is published."""
        seg = active_segment(schedule, t_s)
        if seg is None:
            return True
        self.publish(True, seg.steer, seg.throttle)
        return False

    def publish(self, active: bool, steer: float, throttle: float) -> None:
        """One drive command. Teardown and startup send it inactive and neutral."""
        msg = RoverDriveCommand()
        header = getattr(msg, "header", None)
        if header is not None:
            header.stamp = self._node.get_clock().now().to_msg()
        msg.active = active
        msg.steer = float(steer)
        msg.throttle = float(throttle)
        self._pub.publish(msg)
