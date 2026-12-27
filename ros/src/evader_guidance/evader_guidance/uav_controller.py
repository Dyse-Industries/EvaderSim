"""Base UAV controller interface and built-in Hover/Follow controllers.

Each controller owns its action contract, ROS parameters, setpoint computation,
and post-goal hold pose. ``UavGoalServer`` owns MAVROS startup, arming, takeoff,
landing, battery failsafe, operator latch, and the single-slot run loop.
"""

from __future__ import annotations

import math
import threading
from abc import ABC, abstractmethod
from collections.abc import Callable, Mapping
from typing import Any

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.parameter import Parameter

from evader_guidance.goal_server_base import ActionStep
from evader_guidance.track_watch import TrackWatch
from evader_interfaces.action import UavFollow, UavGuided, UavHover
from evader_interfaces.msg import FlightPhase
from evader_py.guidance.spectate import FollowGains, SpectatorController
from evader_ros.mavros import UavMavrosClient
from evader_ros.msg_io import rover_estimate_from_odom

TAKEOFF_CLEARANCE_M = 1.0  # follow takeoff only leaves the ground; the follow command climbs
_FOLLOW_DEFAULTS: dict[str, float | list[float]] = {
    "kp": 0.5,
    "kff": 1.0,
    "kz": 0.5,
    "height_m": 20.0,
    "coast_height_m": 20.0,
    "v_max": 10.0,
    "vz_max": 1.0,
    "k_yaw": 0.5,
    "yaw_rate_max": 1.0,
    "stale_s": 30.0,
    "max_command_rate_hz": 10.0,
    "trail_m": [0.0, 0.0],
}


class Ros2UavControllerBase(ABC):
    """Standardized interface between ``UavGoalServer`` and one UAV goal controller."""

    action_type: type[Any]
    action_name: str
    goal_name: str
    run_phase: str
    run_modes: frozenset[str] = frozenset({"GUIDED"})

    def __init__(
        self,
        node: Node,
        uav: UavMavrosClient,
        callback_group: ReentrantCallbackGroup,
        *,
        set_phase: Callable[..., None],
        now_s: Callable[[], float],
        log_phase: Callable[[str], None],
    ) -> None:
        """Bind the owning node, MAVROS client, and goal-server phase hooks."""
        self._node = node
        self._uav = uav
        self._cb = callback_group
        self._set_phase = set_phase
        self._now_s = now_s
        self._log_phase = log_phase
        self._goal_height_m = 0.0
        self._phase = ""
        self._phase_t0 = 0.0
        self._running = False

    @property
    def goal_height_m(self) -> float:
        """Operating altitude (m) used by the active goal."""
        return self._goal_height_m

    def declare_parameters(self) -> None:
        """Declare controller-specific ROS parameters on ``self._node``."""
        return

    def on_parameters(self, params: list[Parameter]) -> SetParametersResult:
        """Validate and apply dynamic parameter updates for this controller."""
        _ = params
        return SetParametersResult(successful=True)

    @abstractmethod
    def validate(self, request: Any) -> str | None:
        """Validate goal options at admission. Return an error string or None."""

    @abstractmethod
    def arm(self, request: Any, *, default_height_m: float) -> float:
        """Prepare for a new goal (resolving BUILTIN=0.0). Return takeoff climb height (m)."""

    def begin_run(self, now_s: float) -> None:
        """Enter the controller's run phase after takeoff."""
        self._phase = self.run_phase
        self._phase_t0 = now_s
        self._running = True

    @abstractmethod
    def step(self, goal: Any) -> ActionStep:
        """Send one setpoint and return ``ActionStep(done, phase, distance_m)``."""

    def distance_m(self) -> float:
        """Current goal distance for TAKEOFF feedback."""
        return math.nan

    def hold_pose(self) -> tuple[PoseStamped | None, bool]:
        """Return ``(hold_target, already_held)`` for post-goal HOLD at ``self.goal_height_m``."""
        pose = self._uav.pose()
        if pose is None:
            return None, False
        hold = PoseStamped()
        hold.header = pose.header
        hold.pose.position.x = pose.pose.position.x
        hold.pose.position.y = pose.pose.position.y
        hold.pose.position.z = self.goal_height_m
        hold.pose.orientation = pose.pose.orientation
        return hold, False

    def make_feedback(self, sample: ActionStep) -> Any:
        """Build the action's typed Feedback message."""
        return self.action_type.Feedback(phase=sample.phase, distance_m=sample.distance_m)

    def disarm(self) -> None:
        """Clear per-goal state on teardown."""
        self._running = False


class GuidedController(Ros2UavControllerBase):
    """``UavGuided`` controller: ArduCopter GUIDED pose or velocity setpoints."""

    action_type = UavGuided
    action_name = "~/guided"
    goal_name = "UavGuided"
    run_phase = "GUIDED"
    run_modes = frozenset({"GUIDED"})

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        """Initialize guided command state."""
        super().__init__(*args, **kwargs)
        self._command_type = int(UavGuided.Goal.COMMAND_POSE)
        self._target: PoseStamped | None = None
        self._vx = 0.0
        self._vy = 0.0
        self._yaw_rate = 0.0
        self._duration_s = 0.0

    def validate(self, request: UavGuided.Goal) -> str | None:
        """Require valid command_type, finite altitude/velocity, and non-negative duration."""
        cmd_type = int(request.command_type)
        if cmd_type not in (
            int(UavGuided.Goal.COMMAND_POSE),
            int(UavGuided.Goal.COMMAND_VELOCITY),
        ):
            return f"unknown guided command_type {cmd_type}"
        z = float(request.target.pose.position.z)
        dur = float(request.duration_s)
        if not math.isfinite(z) or z < 0.0:
            return "guided height must be finite and non-negative"
        if not math.isfinite(dur) or dur < 0.0:
            return "duration_s must be finite and non-negative"
        if cmd_type == int(UavGuided.Goal.COMMAND_VELOCITY):
            for label, val in (
                ("vx", float(request.velocity.linear.x)),
                ("vy", float(request.velocity.linear.y)),
                ("yaw_rate", float(request.velocity.angular.z)),
            ):
                if not math.isfinite(val):
                    return f"guided {label} must be finite"
        return None

    def arm(self, request: UavGuided.Goal, *, default_height_m: float) -> float:
        """Resolve builtin altitude/XY/yaw and return climb height."""
        self._command_type = int(request.command_type)
        self._duration_s = float(request.duration_s)
        target = request.target
        pose = self._uav.pose()
        if getattr(request, "current_xy", False) and pose is not None:
            target.pose.position.x = pose.pose.position.x
            target.pose.position.y = pose.pose.position.y
        if float(target.pose.position.z) == 0.0:
            target.pose.position.z = float(default_height_m)
        quat = target.pose.orientation
        if quat.x == quat.y == quat.z == quat.w == 0.0 and pose is not None:
            target.pose.orientation = pose.pose.orientation
        self._target = target
        self._vx = float(request.velocity.linear.x)
        self._vy = float(request.velocity.linear.y)
        self._yaw_rate = float(request.velocity.angular.z)
        self._goal_height_m = float(target.pose.position.z)
        return self._goal_height_m

    def step(self, goal: Any) -> ActionStep:
        """Stream one GUIDED pose or velocity setpoint and check duration_s."""
        if self._command_type == int(UavGuided.Goal.COMMAND_VELOCITY):
            self._set_phase(FlightPhase.VELOCITY, phase="GUIDED")
            self._uav.send_vel_alt(self._vx, self._vy, self._goal_height_m, self._yaw_rate)
            dist = math.nan
        else:
            self._set_phase(FlightPhase.POSE, phase="GUIDED", target=self._target)
            if self._target is not None:
                self._uav.send_pose(self._target)
            dist = self.distance_m()
        elapsed = self._now_s() - self._phase_t0
        done = (
            self._duration_s > 0.0 and elapsed >= self._duration_s and not goal.is_cancel_requested
        )
        return ActionStep(done=done, phase="GUIDED", distance_m=dist)

    def distance_m(self) -> float:
        """3D distance to target pose (NaN in velocity mode)."""
        if self._command_type == int(UavGuided.Goal.COMMAND_VELOCITY):
            return math.nan
        pose, target = self._uav.pose(), self._target
        if pose is None or target is None:
            return math.nan
        a, b = pose.pose.position, target.pose.position
        return math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))


class HoverController(Ros2UavControllerBase):
    """``UavHover`` controller: fly to a target pose in GUIDED and hold for ``hold_s``."""

    action_type = UavHover
    action_name = "~/hover"
    goal_name = "UavHover"
    run_phase = "GOTO"
    run_modes = frozenset({"GUIDED"})

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        """Initialize hover target state."""
        super().__init__(*args, **kwargs)
        self._target: PoseStamped | None = None
        self._hold_s = 0.0
        self._held = False

    def declare_parameters(self) -> None:
        """Declare hover arrival radius."""
        self._node.declare_parameter("arrive_radius_m", 0.5)

    def validate(self, request: UavHover.Goal) -> str | None:
        """Require finite non-negative height (0 = builtin) and hold duration."""
        z = float(request.target.pose.position.z)
        hold = float(request.hold_s)
        if not math.isfinite(z) or z < 0.0:
            return "hover height must be finite and non-negative"
        if not math.isfinite(hold) or hold < 0.0:
            return "hold_s must be finite and non-negative"
        return None

    def arm(self, request: UavHover.Goal, *, default_height_m: float) -> float:
        """Resolve builtin XY, altitude, and yaw, then return climb height."""
        target = request.target
        pose = self._uav.pose()
        if getattr(request, "current_xy", False) and pose is not None:
            target.pose.position.x = pose.pose.position.x
            target.pose.position.y = pose.pose.position.y
        if float(target.pose.position.z) == 0.0:
            target.pose.position.z = float(default_height_m)
        quat = target.pose.orientation
        if quat.x == quat.y == quat.z == quat.w == 0.0 and pose is not None:
            target.pose.orientation = pose.pose.orientation
        self._target = target
        self._hold_s = float(request.hold_s)
        self._goal_height_m = float(target.pose.position.z)
        self._held = False
        return self._goal_height_m

    def step(self, goal: Any) -> ActionStep:
        """Send pose setpoint, transition GOTO -> HOLD inside arrive_radius_m, and check hold_s."""
        dist = self.distance_m()
        radius = float(self._node.get_parameter("arrive_radius_m").value)
        if self._phase == "GOTO" and dist <= radius:
            self._phase = "HOLD"
            self._phase_t0 = self._now_s()
            self._log_phase("HOLD")
        self._set_phase(FlightPhase.POSE, phase=self._phase, target=self._target)
        if self._target is not None:
            self._uav.send_pose(self._target)
            if self._phase == "HOLD":
                self._held = True
        held = self._now_s() - self._phase_t0
        done = self._phase == "HOLD" and held >= self._hold_s and not goal.is_cancel_requested
        return ActionStep(done=done, phase=self._phase, distance_m=dist)

    def distance_m(self) -> float:
        """3D distance from current UAV pose to target pose."""
        pose, target = self._uav.pose(), self._target
        if pose is None or target is None:
            return math.nan
        a, b = pose.pose.position, target.pose.position
        return math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))

    def hold_pose(self) -> tuple[PoseStamped | None, bool]:
        """Keep ``goal.target`` without re-publishing when already in HOLD."""
        if self._phase == "HOLD" and self._held:
            return self._target, True
        return super().hold_pose()


class FollowController(Ros2UavControllerBase):
    """``UavFollow`` controller: enter ArduCopter FOLLOW (mode 23) and stream FOLLOW_TARGET."""

    action_type = UavFollow
    action_name = "~/follow"
    goal_name = "UavFollow"
    run_phase = "FOLLOW"
    run_modes = frozenset({"GUIDED", "FOLLOW"})

    def __init__(self, *args: Any, track: TrackWatch, **kwargs: Any) -> None:
        """Subscribe to ``/ugv/odom`` and initialize follow state."""
        super().__init__(*args, **kwargs)
        self._track = track
        self._lock = threading.Lock()
        self._cmd_lock = threading.Lock()
        self._rover: Any = None
        self._duration_s = 0.0
        self._last_cmd_s = -math.inf
        self._spectator: SpectatorController | None = None
        self._goal_spectator: SpectatorController | None = None
        self._max_cmd_rate_hz = 10.0
        self._node.create_subscription(
            Odometry, "/ugv/odom", self._on_rover, 10, callback_group=self._cb
        )

    def declare_parameters(self) -> None:
        """Declare ``follow.*`` parameters and build the baseline ``SpectatorController``."""
        for name, value in _FOLLOW_DEFAULTS.items():
            self._node.declare_parameter(f"follow.{name}", value)
        self._spectator, self._max_cmd_rate_hz = self._build_spectator()
        self._goal_height_m = float(self._node.get_parameter("follow.height_m").value)

    def _follow_val(self, name: str, overrides: Mapping[str, object]) -> object:
        return (
            overrides[name]
            if name in overrides
            else self._node.get_parameter(f"follow.{name}").value
        )

    def _build_spectator(
        self, overrides: Mapping[str, object] = ()
    ) -> tuple[SpectatorController, float]:
        ov = overrides if isinstance(overrides, Mapping) else {}
        coast = float(self._follow_val("coast_height_m", ov))
        stale_s = float(self._follow_val("stale_s", ov))
        max_rate = float(self._follow_val("max_command_rate_hz", ov))
        for name, value in (
            ("coast_height_m", coast),
            ("stale_s", stale_s),
            ("max_command_rate_hz", max_rate),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"follow.{name} must be finite and positive")
        raw = list(self._follow_val("trail_m", ov) or [])
        if len(raw) % 2:
            raise ValueError("follow.trail_m must hold (speed, distance) pairs")
        gains = FollowGains(
            kp=float(self._follow_val("kp", ov)),
            kff=float(self._follow_val("kff", ov)),
            kz=float(self._follow_val("kz", ov)),
            height_m=float(self._follow_val("height_m", ov)),
            v_max=float(self._follow_val("v_max", ov)),
            vz_max=float(self._follow_val("vz_max", ov)),
            k_yaw=float(self._follow_val("k_yaw", ov)),
            yaw_rate_max=float(self._follow_val("yaw_rate_max", ov)),
            trail=tuple(zip(raw[0::2], raw[1::2], strict=False)),
        )
        return SpectatorController(gains, stale_s=stale_s), max_rate

    def on_parameters(self, params: list[Parameter]) -> SetParametersResult:
        """Check ``follow.*`` changes as a whole and swap the baseline spectator atomically."""
        changed = {
            p.name.removeprefix("follow."): p.value for p in params if p.name.startswith("follow.")
        }
        if not changed:
            return SetParametersResult(successful=True)
        try:
            spectator, max_rate = self._build_spectator(changed)
        except (ValueError, TypeError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        with self._cmd_lock:
            self._spectator = spectator
            self._max_cmd_rate_hz = max_rate
        return SetParametersResult(successful=True)

    def validate(self, request: UavFollow.Goal) -> str | None:
        """Require finite non-negative duration and optional altitude overrides."""
        dur = float(request.duration_s)
        height_m = float(getattr(request, "height_m", 0.0))
        coast_height_m = float(getattr(request, "coast_height_m", 0.0))
        if not math.isfinite(dur) or dur < 0.0:
            return "duration_s must be finite and non-negative"
        if not math.isfinite(height_m) or height_m < 0.0:
            return "follow height_m must be finite and non-negative"
        if not math.isfinite(coast_height_m) or coast_height_m < 0.0:
            return "follow coast_height_m must be finite and non-negative"
        return None

    def arm(self, request: UavFollow.Goal, *, default_height_m: float) -> float:
        """Apply per-goal altitude overrides and return the follow takeoff altitude."""
        _ = default_height_m
        self._duration_s = float(request.duration_s)
        height_m = float(getattr(request, "height_m", 0.0))
        coast_height_m = float(getattr(request, "coast_height_m", 0.0))
        overrides: dict[str, object] = {}
        if height_m > 0.0:
            overrides["height_m"] = height_m
        if coast_height_m > 0.0:
            overrides["coast_height_m"] = coast_height_m
        if overrides:
            spectator, _ = self._build_spectator(overrides)
            with self._cmd_lock:
                self._goal_spectator = spectator
        else:
            with self._cmd_lock:
                self._goal_spectator = None
        self._goal_height_m = (
            height_m if height_m > 0.0 else float(self._node.get_parameter("follow.height_m").value)
        )
        return self._goal_height_m

    def step(self, _goal: Any) -> ActionStep:
        """Publish FOLLOW phase, issue follow command, and check duration_s."""
        self._set_phase(FlightPhase.FOLLOW, phase="FOLLOW")
        self._send_follow()
        elapsed = self._now_s() - self._phase_t0
        done = self._duration_s > 0.0 and elapsed >= self._duration_s
        return ActionStep(done=done, phase="FOLLOW", distance_m=self.distance_m())

    def distance_m(self) -> float:
        """Horizontal distance to the rover."""
        with self._lock:
            rover = self._rover
        pose = self._uav.pose()
        if pose is None or rover is None:
            return math.nan
        return math.hypot(rover[0].x - pose.pose.position.x, rover[0].y - pose.pose.position.y)

    def disarm(self) -> None:
        """Stop rover-driven follow commands and clear per-goal spectator overrides."""
        super().disarm()
        with self._cmd_lock:
            self._goal_spectator = None

    def _on_rover(self, msg: Odometry) -> None:
        with self._lock:
            self._rover = rover_estimate_from_odom(msg)
        if self._running:
            self._send_follow()

    def _send_follow(self) -> None:
        """Send one MAVLink FOLLOW_TARGET message for the rover through MAVROS.

        Nothing is sent while the track is LOST or the estimate is older than ``stale_s``.
        """
        if not self._uav.is_armed():
            return
        if self._uav.mode() != "FOLLOW":
            self._uav.command_mode("FOLLOW")
        with self._lock:
            rover = self._rover
        if rover is None:
            return
        now = self._now_s()
        with self._cmd_lock:
            stale_s = (self._goal_spectator or self._spectator).stale_s
            if self._track.snapshot()[0] or now - rover[1] > stale_s:
                return
            if now - self._last_cmd_s < 1.0 / self._max_cmd_rate_hz:
                return
            self._last_cmd_s = now
        r = rover[0]
        target = self._uav.local_enu_to_global(r.x, r.y, 0.0)
        if target is None:
            return
        lat, lon, alt = target
        speed = r.speed if math.isfinite(r.speed) else 0.0
        vx_n = speed * math.sin(r.heading)
        vy_e = speed * math.cos(r.heading)
        self._uav.send_follow_target(lat, lon, alt, vx_n=vx_n, vy_e=vy_e, vz_d=0.0)
