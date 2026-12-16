"""Rover I/O for the goal server: pose and model inputs, the drive publisher, and Foxglove debug markers."""

from __future__ import annotations

import math

from evader_description.client import Ros2ModelParamClient
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from evader_interfaces.msg import RoverDriveCommand
from evader_py.guidance.playback import (
    DriveCommand,
    WaypointPlayback,
)
from evader_py.vehicles.rover import RoverParams
from evader_ros.msg_io import yaw_of
from evader_ros.qos import LATCHED

_DEBUG_TOPIC = "/_debug/ugv/playback"
_MAP_FRAME = "map"
_STEER_ARROW_LEN_M = 1.5
_MARKER_Z_M = 0.2


def _rgba(r: float, g: float, b: float, a: float = 0.9) -> ColorRGBA:
    return ColorRGBA(r=r, g=g, b=b, a=a)


def _point(x: float, y: float, z: float = _MARKER_Z_M) -> Point:
    return Point(x=float(x), y=float(y), z=float(z))


class RoverInputs:
    """Latest rover pose from ``/ugv/odom`` and drive limits from ``/ugv/description/models``."""

    def __init__(self, node: Node, callback_group: object | None = None) -> None:
        """Subscribe to the rover odometry and the ``rover`` model."""
        self._logger = node.get_logger()
        self.pose: tuple[float, float, float] | None = None
        self.drive_params: RoverParams | None = None
        node.create_subscription(
            Odometry, "/ugv/odom", self._on_odom, 10, callback_group=callback_group
        )
        self.models = Ros2ModelParamClient(node, callback_group=callback_group)
        self.models.on_update("rover", self._on_rover)

    def not_ready(self) -> str | None:
        """Why a trajectory cannot be planned yet, or None."""
        if self.drive_params is None:
            return "no rover drive limits: /ugv/description/models not received"
        if self.pose is None:
            return "no rover pose: /ugv/odom not received"
        return None

    def _on_odom(self, msg: Odometry) -> None:
        """Record the rover's latest ENU pose ``(x, y, yaw_rad)``."""
        p = msg.pose.pose.position
        self.pose = (float(p.x), float(p.y), float(yaw_of(msg.pose.pose.orientation)))

    def _on_rover(self, text: str) -> None:
        """Take the schedule's drive limits from the active ``rover`` model."""
        try:
            params = RoverParams.from_json(text)
        except (KeyError, TypeError, ValueError) as exc:
            self.drive_params = None
            self._logger.error(f"invalid rover model: {exc}")
            return
        self.drive_params = params
        self._logger.info(
            f"drive limits top_speed_mps={params.top_speed_mps:g} "
            f"max_steer_rad={params.max_steer_rad:g}"
        )


class Ros2UgvController:
    """Owns latched ``/ugv/drive_ff`` and ``/_debug/ugv/playback`` markers."""

    def __init__(self, node: Node) -> None:
        """Create the latched drive publisher and Foxglove debug marker publisher."""
        self._node = node
        self._pub = node.create_publisher(RoverDriveCommand, "/ugv/drive_ff", LATCHED)
        self._debug_pub = node.create_publisher(MarkerArray, _DEBUG_TOPIC, 10)

    def step_feedback(
        self, playback: WaypointPlayback, x: float, y: float, yaw_rad: float
    ) -> DriveCommand | None:
        """Step pose-feedback playback, publish ``/ugv/drive_ff`` and debug markers."""
        cmd = playback.step(x, y, yaw_rad)
        if cmd is None:
            self.clear_debug()
            return None
        self.publish(True, cmd.steer, cmd.throttle)
        self._publish_debug(playback, x, y, yaw_rad, cmd)
        return cmd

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

    def clear_debug(self) -> None:
        """Clear all playback debug markers in Foxglove."""
        marker = Marker()
        marker.header.stamp = self._node.get_clock().now().to_msg()
        marker.header.frame_id = _MAP_FRAME
        marker.action = Marker.DELETEALL
        self._debug_pub.publish(MarkerArray(markers=[marker]))

    def _publish_debug(
        self,
        playback: WaypointPlayback,
        x: float,
        y: float,
        yaw_rad: float,
        cmd: DriveCommand,
    ) -> None:
        stamp = self._node.get_clock().now().to_msg()
        markers: list[Marker] = []

        # Polyline connecting all waypoints
        if len(playback.waypoints) >= 2:
            line = Marker()
            line.header.stamp = stamp
            line.header.frame_id = _MAP_FRAME
            line.ns = "waypoints_path"
            line.id = 0
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.scale.x = 0.08
            line.color = _rgba(0.2, 0.8, 1.0, 0.7)
            line.points = [_point(wp.x, wp.y) for wp in playback.waypoints]
            markers.append(line)

        # Individual waypoint spheres: passed=green, active=yellow, upcoming=cyan
        for wp in playback.waypoints:
            sphere = Marker()
            sphere.header.stamp = stamp
            sphere.header.frame_id = _MAP_FRAME
            sphere.ns = "waypoints"
            sphere.id = wp.index
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position = _point(wp.x, wp.y)
            sphere.pose.orientation.w = 1.0
            diameter = 0.35 if wp.index == playback.index else 0.22
            sphere.scale.x = diameter
            sphere.scale.y = diameter
            sphere.scale.z = diameter
            if wp.index < playback.index:
                sphere.color = _rgba(0.2, 0.8, 0.2, 0.5)
            elif wp.index == playback.index:
                sphere.color = _rgba(1.0, 0.85, 0.1, 1.0)
            else:
                sphere.color = _rgba(0.2, 0.8, 1.0, 0.8)
            markers.append(sphere)

        # Steer vector arrow anchored at rover pose
        steer_angle = yaw_rad + cmd.steer * playback.params.max_steer_rad
        arrow = Marker()
        arrow.header.stamp = stamp
        arrow.header.frame_id = _MAP_FRAME
        arrow.ns = "steer"
        arrow.id = 0
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.points = [
            _point(x, y),
            _point(
                x + _STEER_ARROW_LEN_M * math.cos(steer_angle),
                y + _STEER_ARROW_LEN_M * math.sin(steer_angle),
            ),
        ]
        arrow.scale.x = 0.08  # shaft diameter
        arrow.scale.y = 0.18  # head diameter
        arrow.scale.z = 0.25  # head length
        arrow.color = _rgba(1.0, 0.25, 0.2, 0.95) if cmd.reversing else _rgba(0.2, 0.95, 0.3, 0.95)
        markers.append(arrow)

        self._debug_pub.publish(MarkerArray(markers=markers))
