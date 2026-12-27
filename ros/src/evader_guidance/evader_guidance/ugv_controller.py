"""Rover I/O for the goal server: odom/model inputs and Foxglove plan debug markers."""

from __future__ import annotations

import math
from collections.abc import Callable

import numpy as np
from evader_description.client import Ros2ModelParamClient
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from evader_interfaces.msg import TrackStatus
from evader_py.guidance.ilqr import PlanStepCommand, PlanTracker
from evader_py.vehicles.rover import IV, IX, IY, IYAW, NX, RoverParams
from evader_ros.msg_io import yaw_of

_DEBUG_TOPIC = "/_debug/ugv/playback"
_MAP_FRAME = "map"
_STEER_ARROW_LEN_M = 1.5
_MARKER_Z_M = 0.2


def _rgba(r: float, g: float, b: float, a: float = 0.9) -> ColorRGBA:
    return ColorRGBA(r=r, g=g, b=b, a=a)


def _point(x: float, y: float, z: float = _MARKER_Z_M) -> Point:
    return Point(x=float(x), y=float(y), z=float(z))


class RoverInputs:
    """Latest rover pose/speed from ``/ugv/odom`` and ``RoverParams`` from ``/ugv/description/models``."""

    def __init__(
        self,
        node: Node,
        callback_group: object | None = None,
        *,
        on_odom: Callable[[Odometry], None] | None = None,
        on_rover: Callable[[RoverParams], None] | None = None,
    ) -> None:
        """Subscribe to the rover odometry and the ``rover`` model."""
        self._logger = node.get_logger()
        self._on_odom_cb = on_odom
        self._on_rover_cb = on_rover
        self.pose: tuple[float, float, float] | None = None
        self.speed: float = 0.0
        self.odom_stamp_s: float | None = None
        self.pos_std_m: float = 0.0
        self.yaw_std_rad: float = 0.0
        self.track_locked: bool = False
        self.drive_params: RoverParams | None = None
        node.create_subscription(
            Odometry, "/ugv/odom", self._on_odom, 10, callback_group=callback_group
        )
        node.create_subscription(
            TrackStatus,
            "/ugv/track_status",
            self._on_track_status,
            10,
            callback_group=callback_group,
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

    def initial_state(self) -> np.ndarray | None:
        """Current 8-state ``Rover`` vector built from ``/ugv/odom``, or None before first odom."""
        if self.pose is None:
            return None
        state = np.zeros(NX, dtype=float)
        state[IX], state[IY], state[IYAW] = self.pose
        state[IV] = self.speed
        return state

    def _on_track_status(self, msg: TrackStatus) -> None:
        """Track whether the beacon estimator currently has a locked visual fix."""
        self.track_locked = int(msg.state) == TrackStatus.LOCKED

    def _on_odom(self, msg: Odometry) -> None:
        """Record the rover's latest ENU pose ``(x, y, yaw_rad)``, speed, stamp, and stds."""
        p = msg.pose.pose.position
        self.pose = (float(p.x), float(p.y), float(yaw_of(msg.pose.pose.orientation)))
        self.speed = float(msg.twist.twist.linear.x)
        stamp = msg.header.stamp
        self.odom_stamp_s = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        cov = msg.pose.covariance
        if len(cov) >= 36:
            var_xy = max(0.0, float(cov[0])) + max(0.0, float(cov[7]))
            self.pos_std_m = math.sqrt(var_xy)
            self.yaw_std_rad = math.sqrt(max(0.0, float(cov[35])))
        if self._on_odom_cb is not None:
            self._on_odom_cb(msg)

    def _on_rover(self, text: str) -> None:
        """Update active ``RoverParams`` from the ``rover`` model."""
        try:
            params = RoverParams.from_json(text)
        except (KeyError, TypeError, ValueError) as exc:
            self.drive_params = None
            self._logger.error(f"invalid rover model: {exc}")
            return
        self.drive_params = params
        if self._on_rover_cb is not None:
            self._on_rover_cb(params)
        self._logger.info(
            f"drive limits top_speed_mps={params.top_speed_mps:g} "
            f"max_steer_rad={params.max_steer_rad:g}"
        )


class Ros2UgvController:
    """Owns ``/_debug/ugv/playback`` Foxglove markers for the active planned trajectory."""

    def __init__(self, node: Node) -> None:
        """Create the Foxglove debug marker publisher."""
        self._node = node
        self._debug_pub = node.create_publisher(MarkerArray, _DEBUG_TOPIC, 10)

    def clear_debug(self) -> None:
        """Clear all playback debug markers in Foxglove."""
        marker = Marker()
        marker.header.stamp = self._node.get_clock().now().to_msg()
        marker.header.frame_id = _MAP_FRAME
        marker.action = Marker.DELETEALL
        self._debug_pub.publish(MarkerArray(markers=[marker]))

    def publish_debug(
        self,
        tracker: PlanTracker,
        x: float,
        y: float,
        yaw_rad: float,
        cmd: PlanStepCommand,
    ) -> None:
        """Publish the planned trajectory, active target point, and steer arrow."""
        if self._debug_pub.get_subscription_count() == 0:
            return
        stamp = self._node.get_clock().now().to_msg()
        states = tracker.plan.states
        markers: list[Marker] = []

        if len(states) >= 2:
            line = Marker()
            line.header.stamp = stamp
            line.header.frame_id = _MAP_FRAME
            line.ns = "planned_path"
            line.id = 0
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.scale.x = 0.08
            line.color = _rgba(0.2, 0.8, 1.0, 0.85)
            line.points = [_point(float(s[IX]), float(s[IY])) for s in states]
            markers.append(line)

        target = Marker()
        target.header.stamp = stamp
        target.header.frame_id = _MAP_FRAME
        target.ns = "active_target"
        target.id = 0
        target.type = Marker.SPHERE
        target.action = Marker.ADD
        target.pose.position = _point(float(states[cmd.index, IX]), float(states[cmd.index, IY]))
        target.pose.orientation.w = 1.0
        target.scale.x = target.scale.y = target.scale.z = 0.3
        target.color = _rgba(1.0, 0.85, 0.1, 1.0)
        markers.append(target)

        steer_angle = yaw_rad + cmd.steer * tracker.plan.params.max_steer_rad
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
        arrow.scale.x = 0.08
        arrow.scale.y = 0.18
        arrow.scale.z = 0.25
        arrow.color = (
            _rgba(1.0, 0.25, 0.2, 0.95) if cmd.vx_mps < 0.0 else _rgba(0.2, 0.95, 0.3, 0.95)
        )
        markers.append(arrow)

        self._debug_pub.publish(MarkerArray(markers=markers))
