"""Rover I/O for the goal server: odom/model inputs and Foxglove plan debug markers."""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from collections.abc import Callable, Sequence
from typing import Any

import numpy as np
from evader_description.client import Ros2ModelParamClient
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from evader_guidance.goal_server_base import ActionStep
from evader_interfaces.action import UgvAuto, UgvGuided, UgvManual
from evader_interfaces.msg import TrackStatus
from evader_py.guidance.ilqr import RoverPlanner
from evader_py.guidance.plan import IlqrConfig, resolve_cruise_speed, validate_waypoints
from evader_py.guidance.plan_tracker import PlanStepCommand, PlanTracker
from evader_py.vehicles.rover import IV, IX, IY, IYAW, NX, RoverParams
from evader_ros.mavros import UgvMavrosClient
from evader_ros.msg_io import yaw_of

_DEBUG_TOPIC = "/_debug/ugv/playback"
_MAP_FRAME = "map"
_MARKER_Z_M = 0.2
_ODOM_STALE_S = 0.5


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
        self.track_state: int = int(TrackStatus.ACQUIRING)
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
        """Track the beacon estimator state and whether it holds a locked visual fix."""
        self.track_state = int(msg.state)
        self.track_locked = self.track_state == TrackStatus.LOCKED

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
        """Clear all playback and waypoint debug markers in Foxglove."""
        marker = Marker()
        marker.header.stamp = self._node.get_clock().now().to_msg()
        marker.header.frame_id = _MAP_FRAME
        marker.action = Marker.DELETEALL
        self._debug_pub.publish(MarkerArray(markers=[marker]))

    def publish_waypoints(
        self,
        xs: Sequence[float],
        ys: Sequence[float],
        *,
        active_index: int | None = None,
    ) -> None:
        """Publish goal waypoints (spheres + connecting line) on ``/_debug/ugv/playback``."""
        if self._debug_pub.get_subscription_count() == 0 or not xs:
            return
        stamp = self._node.get_clock().now().to_msg()
        pts = [_point(float(x), float(y)) for x, y in zip(xs, ys, strict=True)]
        markers: list[Marker] = []

        spheres = Marker()
        spheres.header.stamp = stamp
        spheres.header.frame_id = _MAP_FRAME
        spheres.ns = "waypoints"
        spheres.id = 0
        spheres.type = Marker.SPHERE_LIST
        spheres.action = Marker.ADD
        spheres.pose.orientation.w = 1.0
        spheres.scale.x = spheres.scale.y = spheres.scale.z = 0.10
        spheres.color = _rgba(1.0, 0.9, 0.1, 0.95)
        spheres.points = pts
        markers.append(spheres)

        if len(pts) >= 2:
            line = Marker()
            line.header.stamp = stamp
            line.header.frame_id = _MAP_FRAME
            line.ns = "waypoint_path"
            line.id = 0
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.scale.x = 0.02
            line.color = _rgba(1.0, 0.9, 0.1, 0.65)
            line.points = pts
            markers.append(line)

        if active_index is not None and 0 <= active_index < len(pts):
            active = Marker()
            active.header.stamp = stamp
            active.header.frame_id = _MAP_FRAME
            active.ns = "active_waypoint"
            active.id = 0
            active.type = Marker.SPHERE
            active.action = Marker.ADD
            active.pose.position = pts[active_index]
            active.pose.orientation.w = 1.0
            active.scale.x = active.scale.y = active.scale.z = 0.14
            active.color = _rgba(0.1, 1.0, 0.9, 0.95)
            markers.append(active)

        self._debug_pub.publish(MarkerArray(markers=markers))

    def publish_debug(
        self,
        tracker: PlanTracker,
        cmd: PlanStepCommand,
    ) -> None:
        """Publish the global window, active local trajectory, and target point."""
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
            line.scale.x = 0.03
            line.color = _rgba(0.2, 0.8, 1.0, 0.70)
            line.points = [_point(float(s[IX]), float(s[IY])) for s in states]
            markers.append(line)

        local = tracker.local_plan
        if local is not None and len(local.states) >= 2:
            loc_line = Marker()
            loc_line.header.stamp = stamp
            loc_line.header.frame_id = _MAP_FRAME
            loc_line.ns = "local_path"
            loc_line.id = 0
            loc_line.type = Marker.LINE_STRIP
            loc_line.action = Marker.ADD
            loc_line.scale.x = 0.04
            loc_line.color = _rgba(0.2, 1.0, 0.45, 0.95)
            loc_line.points = [_point(float(s[IX]), float(s[IY])) for s in local.states]
            markers.append(loc_line)

        dbg = tracker.last_debug
        tx, ty = (
            (float(dbg.ref_x[IX]), float(dbg.ref_x[IY]))
            if dbg is not None
            else (float(states[cmd.index, IX]), float(states[cmd.index, IY]))
        )
        target = Marker()
        target.header.stamp = stamp
        target.header.frame_id = _MAP_FRAME
        target.ns = "active_target"
        target.id = 0
        target.type = Marker.SPHERE
        target.action = Marker.ADD
        target.pose.position = _point(tx, ty)
        target.pose.orientation.w = 1.0
        target.scale.x = target.scale.y = target.scale.z = 0.10
        target.color = _rgba(1.0, 0.85, 0.1, 1.0)
        markers.append(target)

        self._debug_pub.publish(MarkerArray(markers=markers))


class Ros2UgvControllerBase(ABC):
    """Thin AP-mode adapter for ``UgvGoalServer``."""

    action_type: type[Any]
    action_name: str
    goal_name: str
    target_mode: str

    def __init__(
        self,
        ugv: UgvMavrosClient,
        inputs: RoverInputs,
        debug: Ros2UgvController,
        *,
        now_s: Callable[[], float],
        step_period_s: Callable[[], float],
    ) -> None:
        """Bind MAVROS client, rover inputs, debug publisher, and clock hooks."""
        self._ugv = ugv
        self._inputs = inputs
        self._debug = debug
        self._now_s = now_s
        self._step_period_s = step_period_s

    @abstractmethod
    def validate(self, request: Any) -> str | None:
        """Validate goal options at admission. Return an error string or None."""

    @abstractmethod
    def prepare(self, request: Any) -> str | None:
        """Prepare mode state (plan / upload) when execution begins. Return error or None."""

    @abstractmethod
    def step(self) -> ActionStep:
        """Run one control/monitoring tick and return ``ActionStep(done, phase)``."""

    @abstractmethod
    def publish_feedback(self, goal: Any) -> None:
        """Publish typed action feedback for the active goal."""

    @abstractmethod
    def disarm(self) -> None:
        """Clear per-goal state on teardown."""


class UgvManualController(Ros2UgvControllerBase):
    """ArduRover ``MANUAL`` mode driven by closed-loop iLQR via ``MANUAL_CONTROL``."""

    action_type = UgvManual
    action_name = "~/manual"
    goal_name = "UgvManual"
    target_mode = "MANUAL"

    def __init__(
        self,
        *args: Any,
        planner: RoverPlanner,
        get_config: Callable[[], IlqrConfig],
        **kwargs: Any,
    ) -> None:
        """Hold the shared iLQR planner and dynamic config accessor."""
        super().__init__(*args, **kwargs)
        self._planner = planner
        self._get_config = get_config
        self._tracker: PlanTracker | None = None
        self._last_cmd: PlanStepCommand | None = None
        self._last_step_s: float | None = None

    def validate(self, request: UgvManual.Goal) -> str | None:
        """Validate rover readiness and waypoint inputs without blocking on iLQR solves."""
        why = self._inputs.not_ready()
        if why is not None:
            return why
        params = self._inputs.drive_params or self._planner.params
        try:
            validate_waypoints(request.x, request.y)
            resolve_cruise_speed(float(request.speed_mps), params)
        except ValueError as exc:
            return str(exc)
        return None

    def prepare(self, request: UgvManual.Goal) -> str | None:
        """Seed the bounded global/local plans and start the async ``PlanTracker`` worker."""
        if self._tracker is not None:
            self._tracker.close()
            self._tracker = None
        x0 = self._inputs.initial_state()
        if x0 is None:
            return "no rover pose: /ugv/odom not received"
        params = self._inputs.drive_params or self._planner.params
        try:
            self._tracker = PlanTracker.from_waypoints(
                x0,
                request.x,
                request.y,
                params,
                speed_mps=float(request.speed_mps),
                config=self._get_config(),
                async_solve=True,
            )
        except ValueError as exc:
            return str(exc)
        self._last_cmd = None
        self._last_step_s = None
        self._debug.publish_waypoints(request.x, request.y)
        return None

    def update_config(self, cfg: IlqrConfig) -> None:
        """Apply updated iLQR config to the active tracker if running."""
        if self._tracker is not None:
            self._tracker.update_config(cfg)

    def step(self) -> ActionStep:
        """Step the 20 Hz LQR tracker and publish ``MANUAL_CONTROL`` without blocking."""
        if self._tracker is None:
            return ActionStep(done=True, phase="MANUAL")
        now_s = self._now_s()
        dt_s = (
            self._step_period_s()
            if self._last_step_s is None
            else max(0.0, now_s - self._last_step_s)
        )
        self._last_step_s = now_s
        pose = self._inputs.pose
        odom_stamp = self._inputs.odom_stamp_s
        raw_age_s = 0.0 if odom_stamp is None else max(0.0, now_s - odom_stamp)
        odom_fresh = (
            pose is not None
            and raw_age_s <= _ODOM_STALE_S
            and self._inputs.track_state != TrackStatus.LOST
        )
        if odom_fresh and pose is not None:
            lead_s = min(_ODOM_STALE_S, raw_age_s)
            cfg = self._get_config()
            allow_replan = (
                self._inputs.track_locked
                and self._inputs.pos_std_m <= cfg.replan_max_pos_std_m
                and self._inputs.yaw_std_rad <= cfg.replan_max_yaw_std_rad
            )
            self._last_cmd = self._tracker.step(
                *pose,
                self._inputs.speed,
                dt_s=dt_s,
                lead_s=lead_s,
                allow_replan=allow_replan,
                now_s=now_s,
            )
            if self._last_cmd is not None and self._tracker.stalled(pose[0], pose[1], dt_s):
                raise RuntimeError(f"no progress for {cfg.progress_timeout_s:g} s")
        else:
            self._last_cmd = self._tracker.step_open_loop(dt_s, now_s=now_s)
        if self._last_cmd is None:
            self._tracker.close()
            self._tracker = None
            self._debug.clear_debug()
            return ActionStep(done=True, phase="MANUAL")
        self._ugv.send_manual_control(self._last_cmd.steer, self._last_cmd.throttle)
        self._debug.publish_debug(self._tracker, self._last_cmd)
        return ActionStep(done=False, phase="MANUAL")

    def publish_feedback(self, goal: Any) -> None:
        """Publish ``UgvManual.Feedback`` from the latest tracker command."""
        cmd = self._last_cmd
        if cmd is None:
            return
        goal.publish_feedback(
            UgvManual.Feedback(
                index=cmd.index,
                course_rad=cmd.course_rad,
                speed_mps=cmd.vx_mps,
                steer=cmd.steer,
                throttle=cmd.throttle,
            )
        )

    def disarm(self) -> None:
        """Stop background solver thread, drop tracker state, and clear waypoint markers."""
        if self._tracker is not None:
            self._tracker.close()
            self._tracker = None
        self._debug.clear_debug()
        self._last_cmd = None
        self._last_step_s = None


class UgvGuidedController(Ros2UgvControllerBase):
    """ArduRover ``GUIDED`` mode forwarding a local ENU target pose via MAVROS."""

    action_type = UgvGuided
    action_name = "~/guided"
    goal_name = "UgvGuided"
    target_mode = "GUIDED"

    def __init__(self, *args: Any, arrival_radius_m: Callable[[], float], **kwargs: Any) -> None:
        """Initialize guided target state."""
        super().__init__(*args, **kwargs)
        self._arrival_radius_m = arrival_radius_m
        self._target: PoseStamped | None = None
        self._timeout_s = 0.0
        self._start_s = 0.0

    def validate(self, request: UgvGuided.Goal) -> str | None:
        """Require finite target XY and non-negative speed/timeout."""
        p = request.target.pose.position
        if not (math.isfinite(float(p.x)) and math.isfinite(float(p.y))):
            return "guided target x and y must be finite"
        if not math.isfinite(float(request.speed_mps)) or float(request.speed_mps) < 0.0:
            return "speed_mps must be finite and non-negative"
        if not math.isfinite(float(request.timeout_s)) or float(request.timeout_s) < 0.0:
            return "timeout_s must be finite and non-negative"
        return None

    def prepare(self, request: UgvGuided.Goal) -> str | None:
        """Store target pose and deadline, and publish the target marker."""
        self._target = request.target
        self._timeout_s = float(request.timeout_s)
        self._start_s = self._now_s()
        p = request.target.pose.position
        self._debug.publish_waypoints([float(p.x)], [float(p.y)], active_index=0)
        return None

    def _distance_m(self) -> float:
        pose, target = self._inputs.pose, self._target
        if pose is None or target is None:
            return math.nan
        return math.hypot(target.pose.position.x - pose[0], target.pose.position.y - pose[1])

    def step(self) -> ActionStep:
        """Send GUIDED pose setpoint and check arrival or timeout."""
        if self._target is None:
            return ActionStep(done=True, phase="GUIDED")
        self._ugv.send_pose(self._target)
        p = self._target.pose.position
        self._debug.publish_waypoints([float(p.x)], [float(p.y)], active_index=0)
        dist = self._distance_m()
        arrived = math.isfinite(dist) and dist <= self._arrival_radius_m()
        timed_out = self._timeout_s > 0.0 and (self._now_s() - self._start_s) >= self._timeout_s
        if arrived or timed_out:
            self._debug.clear_debug()
        return ActionStep(done=arrived or timed_out, phase="GUIDED", distance_m=dist)

    def publish_feedback(self, goal: Any) -> None:
        """Publish ``UgvGuided.Feedback``."""
        goal.publish_feedback(UgvGuided.Feedback(phase="GUIDED", distance_m=self._distance_m()))

    def disarm(self) -> None:
        """Clear target and waypoint markers on teardown."""
        self._debug.clear_debug()
        self._target = None


class UgvAutoController(Ros2UgvControllerBase):
    """ArduRover ``AUTO`` mode uploading local ENU waypoints via MAVROS ``mission/push``."""

    action_type = UgvAuto
    action_name = "~/auto"
    goal_name = "UgvAuto"
    target_mode = "AUTO"

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        """Initialize AUTO mission tracking state."""
        super().__init__(*args, **kwargs)
        self._xs: list[float] = []
        self._ys: list[float] = []
        self._vs: list[float] = []
        self._last_nav_seq: int | None = None

    def validate(self, request: UgvAuto.Goal) -> str | None:
        """Require non-empty equal-length finite waypoint arrays."""
        n = len(request.x)
        if n == 0 or len(request.y) != n or (len(request.v) not in (0, n)):
            return "auto waypoints x, y (and optional v) must be non-empty and equal length"
        if not all(math.isfinite(float(v)) for v in (*request.x, *request.y, *request.v)):
            return "auto waypoints must be finite"
        return None

    def prepare(self, request: UgvAuto.Goal) -> str | None:
        """Clear, upload waypoints with speed items, and reset mission cursor to 0."""
        self._xs = [float(v) for v in request.x]
        self._ys = [float(v) for v in request.y]
        self._vs = [float(v) for v in request.v]
        self._last_nav_seq = self._ugv.push_enu_mission(self._xs, self._ys, self._vs)
        if self._last_nav_seq is None:
            return "ugv mission push failed"
        self._debug.publish_waypoints(self._xs, self._ys, active_index=0)
        return None

    def _current_seq(self) -> int:
        reached = self._ugv.mission_reached_seq()
        if reached is None:
            return 0
        return min(reached + 1, len(self._xs))

    def _distance_m(self) -> float:
        pose = self._inputs.pose
        if pose is None or not self._xs:
            return math.nan
        idx = min(self._current_seq(), len(self._xs) - 1)
        return math.hypot(self._xs[idx] - pose[0], self._ys[idx] - pose[1])

    def step(self) -> ActionStep:
        """Check whether ArduRover reported reaching the final NAV_WAYPOINT."""
        reached = self._ugv.mission_reached_seq()
        done = (
            self._last_nav_seq is not None and reached is not None and reached >= self._last_nav_seq
        )
        if done:
            self._debug.clear_debug()
        elif self._xs:
            self._debug.publish_waypoints(self._xs, self._ys, active_index=self._current_seq())
        return ActionStep(done=done, phase="AUTO", distance_m=self._distance_m())

    def publish_feedback(self, goal: Any) -> None:
        """Publish ``UgvAuto.Feedback``."""
        goal.publish_feedback(
            UgvAuto.Feedback(
                phase="AUTO",
                current_seq=self._current_seq(),
                total_waypoints=len(self._xs),
                distance_m=self._distance_m(),
            )
        )

    def disarm(self) -> None:
        """Clear local waypoint list and markers on teardown."""
        self._debug.clear_debug()
        self._xs = []
        self._ys = []
        self._vs = []
        self._last_nav_seq = None
