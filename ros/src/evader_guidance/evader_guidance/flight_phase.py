"""Quad flight phase: published on the flight-phase topic and logged when it changes."""

from __future__ import annotations

from typing import Any

from rclpy.node import Node

from evader_interfaces.msg import FlightPhase
from evader_ros.msg_io import Ros2FlightPhasePub


class FlightPhaseReport:
    """The goal's current phase name, its flight-phase message, and a log line per change."""

    def __init__(self, node: Node, topic: str) -> None:
        """Create the latched flight-phase publisher."""
        self._pub = Ros2FlightPhasePub(node, topic)
        self._logger = node.get_logger()
        self.phase = ""
        self._logged = ""

    def publish(self, mode: str, *, phase: str, target: Any = None) -> None:
        """Set the phase and publish ``mode`` with an optional target pose."""
        self.phase = phase
        self._pub.publish(mode, target, phase=phase)

    def idle(self) -> None:
        """Publish the idle phase."""
        self.publish(FlightPhase.IDLE, phase="idle")

    def log(self, phase: str) -> None:
        """Set the phase without publishing. A new phase is logged once."""
        self.phase = phase
        if phase != self._logged:
            self._logged = phase
            self._logger.info(f"phase {phase}")

    def reset_log(self) -> None:
        """Log the next phase even when it repeats the last one."""
        self._logged = ""
