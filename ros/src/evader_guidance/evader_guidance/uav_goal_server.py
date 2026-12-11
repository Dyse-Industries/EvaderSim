#!/usr/bin/env python
"""Quad MAVROS goal server: one HoverAt or FollowCar goal at a time.

This is the server for the quad's mavros connection. It sets GUIDED, arms, takes off,
and lands, and it configures and activates the beacon detector and the setpoint
controller for the goal. It does not publish position or velocity setpoints. Those
come from uav_setpoint_controller while /uav/flight_phase asks for them.

The car estimator is not managed here. It stays the ordinary node the launch starts.

HoverAt: CONNECT -> activate detector/setpoints -> ARM -> TAKEOFF -> GOTO -> HOLD -> LAND.
A cancel or abort lands.
FollowCar: CONNECT -> activate detector/setpoints -> ARM -> TAKEOFF (to follow.height_m)
-> FOLLOW -> LAND.
A lost track is recorded and the goal continues; the setpoint controller commands zero.
During FOLLOW the server publishes /uav/rover_arm_command (ARM while LOCKED/COASTING,
DISARM otherwise) so stick forward cannot drive a disarmed rover. Outside FOLLOW it
forces DISARM, then RELEASE when idle. A low battery on either vehicle publishes idle,
lands if the quad is flying, and ends the goal. Leaving GUIDED or disarming during
FOLLOW ends the goal without landing.

All autopilot traffic goes through mavros under the `mavros` namespace prefix.
"""

import atexit
import math
import os
import signal
import threading
import time
from collections.abc import Callable

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.msg import State as LifeState
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, MessageInterval, SetMode
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.client import Client
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger

from evader_guidance.emergency_shutdown import send_raw_land_burst
from evader_guidance.goal_programs import (
    FollowCarProgram,
    GoalContext,
    GoalProgram,
    HoverAtProgram,
    SetpointMode,
)
from evader_guidance.rover_arm_policy import rover_arm_command
from evader_interfaces.action import FollowCar, HoverAt
from evader_interfaces.msg import FlightPhase, RoverArmCommand, TrackStatus
from evader_msg_io import Ros2FlightPhasePub, car_estimate_from_odom
from evader_py.guidance import viewing_follow as law

LOCAL_POSITION_NED = 32
ATTITUDE_QUATERNION = 31
# The estimator stays a plain node while its failure is under investigation.
MANAGED = ("/uav/beacon_detector", "/uav/setpoint_controller")


class Aborted(Exception):
    """Raised to abort the active goal."""


class Preempted(Exception):
    """Raised when a new goal preempts the active goal in mid-air."""


class Released(Exception):
    """The quad left GUIDED or disarmed during flight: pilot or failsafe has it."""


class BatteryLow(Exception):
    """A vehicle reported a battery percentage under battery_low_fraction."""


class UavGoalServer(Node):
    """MAVROS server for one HoverAt or FollowCar goal at a time."""

    def __init__(self) -> None:
        """Declare parameters and connect the mavros and action interfaces."""
        super().__init__("uav_goal_server")
        self.declare_parameter("mavros_ns", "/uav/mavros")
        self.declare_parameter(
            "pose_rate_hz", 50.0
        )  # architecture §2.1: attitude and local position at 50 Hz
        self.declare_parameter("setpoint_rate_hz", 10.0)
        self.declare_parameter("arrive_radius_m", 0.5)
        self.declare_parameter("arm_timeout_s", 300.0)
        self.declare_parameter("phase_timeout_s", 120.0)
        # Climb height and the trail for feedback distance. Command gains live on the
        # setpoint controller. battery_low_fraction has no default: none is measured.
        self.declare_parameter("follow.height_m", Parameter.Type.DOUBLE)
        self.declare_parameter("follow.trail_m", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("battery_low_fraction", Parameter.Type.DOUBLE)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        ns = p("mavros_ns")
        cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.state = None
        self.pose = None
        self.rates_set = False
        self.car = None  # (law.CarEstimate, stamp in s)
        self.track = None
        self.track_lost = False
        self.uav_low = False
        self.ugv_low = False
        self.landing = False
        self.following = False
        self.distance_gains = None
        self.last_phase = None
        self._rover_arm_cmd = RoverArmCommand.RELEASE
        self.create_subscription(State, f"{ns}/state", self._on_state, 10, callback_group=cb)
        self.create_subscription(
            PoseStamped,
            f"{ns}/local_position/pose",
            self._on_pose,
            qos_profile_sensor_data,
            callback_group=cb,
        )
        self.create_subscription(Odometry, "/ugv/odom", self._on_car, 10, callback_group=cb)
        self.create_subscription(
            TrackStatus, "/ugv/track_status", self._on_track, 10, callback_group=cb
        )
        self.create_subscription(
            BatteryState,
            f"{ns}/battery",
            lambda m: self._on_battery("uav", m),
            qos_profile_sensor_data,
            callback_group=cb,
        )
        self.create_subscription(
            BatteryState,
            "/ugv/mavros/battery",
            lambda m: self._on_battery("ugv", m),
            qos_profile_sensor_data,
            callback_group=cb,
        )
        self.phase_pub = Ros2FlightPhasePub(self, "/uav/flight_phase")
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        latch = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._rover_arm_pub = self.create_publisher(
            RoverArmCommand, "/uav/rover_arm_command", latch
        )
        self._diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.create_timer(1.0, self._publish_diagnostics, callback_group=cb)
        self._publish_rover_arm(RoverArmCommand.DISARM)
        self.life = {
            node: (
                self.create_client(GetState, f"{node}/get_state", callback_group=cb),
                self.create_client(ChangeState, f"{node}/change_state", callback_group=cb),
            )
            for node in MANAGED
        }
        self.cli_mode = self.create_client(SetMode, f"{ns}/set_mode", callback_group=cb)
        self.cli_arm = self.create_client(CommandBool, f"{ns}/cmd/arming", callback_group=cb)
        self.cli_takeoff = self.create_client(CommandTOL, f"{ns}/cmd/takeoff", callback_group=cb)
        self.cli_interval = self.create_client(
            MessageInterval, f"{ns}/set_message_interval", callback_group=cb
        )
        self.busy = False
        self._exec_lock = threading.Lock()
        self._goal_gen = 0
        self._active_gen = 0
        self._active_goal: ServerGoalHandle | None = None
        self._land_requested = False
        self._shutdown_done = False
        self._arm_commanded = False
        self._mavros_connected: bool | None = None
        self.create_service(Trigger, "~/land", self._on_land_srv, callback_group=cb)
        ActionServer(
            self,
            HoverAt,
            "~/hover_at",
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=cb,
        )
        ActionServer(
            self,
            FollowCar,
            "~/follow_car",
            execute_callback=self._execute_follow,
            goal_callback=self._on_follow_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=cb,
        )
        self.get_logger().info(f"mavros_ns={ns} managed={list(MANAGED)}")

    # --- inputs ---------------------------------------------------------------------
    def _on_state(self, msg: State) -> None:
        connected = bool(msg.connected)
        with self.lock:
            prev = self._mavros_connected
            self.state = msg
            self._mavros_connected = connected
        if prev is None or connected != prev:
            self.get_logger().info(f"mavros {'connected' if connected else 'disconnected'}")

    def _on_pose(self, msg: PoseStamped) -> None:
        with self.lock:
            self.pose = msg

    def _on_track(self, msg: TrackStatus) -> None:
        lost = msg.state == TrackStatus.LOST
        with self.lock:
            changed = lost != self.track_lost
            self.track = msg
            self.track_lost = lost
            following = self.following
            idle = not self.busy
            track_state = int(msg.state)
        if changed:
            self.get_logger().info("track lost" if lost else "track held")
        self._sync_rover_arm(following=following, idle=idle, track_state=track_state)

    def _publish_diagnostics(self) -> None:
        st, pose = self._snapshot()
        connected = bool(st and st.connected)
        pose_ok = pose is not None
        phase = getattr(self, "phase", "IDLE")
        if not connected:
            level, msg = DiagnosticStatus.ERROR, "mavros disconnected"
        elif not pose_ok:
            level, msg = DiagnosticStatus.WARN, "waiting for local_position/pose"
        else:
            level, msg = DiagnosticStatus.OK, f"phase={phase}"
        now = self.get_clock().now().to_msg()
        diag = DiagnosticStatus(
            level=level,
            name="uav_goal_server: status",
            message=msg,
            hardware_id="uav",
            values=[
                KeyValue(key="phase", value=str(phase)),
                KeyValue(key="mavros_connected", value=str(connected).lower()),
                KeyValue(key="pose_ok", value=str(pose_ok).lower()),
                KeyValue(key="armed", value=str(bool(st and st.armed)).lower()),
                KeyValue(key="mode", value=st.mode if st else "unknown"),
                KeyValue(key="rover_arm_cmd", value=str(self._rover_arm_cmd)),
            ],
        )
        arr = DiagnosticArray(status=[diag])
        arr.header.stamp = now
        self._diag_pub.publish(arr)

    def _publish_rover_arm(self, command: int) -> None:
        """Latch one RoverArmCommand value if it changed."""
        command = int(command)
        if command == self._rover_arm_cmd:
            return
        self._rover_arm_cmd = command
        msg = RoverArmCommand()
        msg.command = command
        self._rover_arm_pub.publish(msg)
        names = {
            RoverArmCommand.RELEASE: "RELEASE",
            RoverArmCommand.DISARM: "DISARM",
            RoverArmCommand.ARM: "ARM",
        }
        self.get_logger().info(f"rover_arm_command {names.get(command, command)}")

    def _sync_rover_arm(
        self,
        *,
        following: bool | None = None,
        idle: bool | None = None,
        track_state: int | None = None,
    ) -> None:
        """Recompute and publish the rover arm command from FollowCar state."""
        with self.lock:
            if following is None:
                following = self.following
            if idle is None:
                idle = not self.busy
            if track_state is None:
                track_state = int(self.track.state) if self.track is not None else None
        self._publish_rover_arm(rover_arm_command(following, idle, track_state))

    def _on_battery(self, vehicle: str, msg: BatteryState) -> None:
        """Remember a low battery. A missing or negative percentage is unknown, not low."""
        pct = msg.percentage
        try:
            limit = self._battery_limit()
        except (ValueError, ParameterUninitializedException):
            return
        low = math.isfinite(pct) and pct >= 0.0 and pct < limit
        with self.lock:
            prev = self.uav_low if vehicle == "uav" else self.ugv_low
            if vehicle == "uav":
                self.uav_low = low
            else:
                self.ugv_low = low
        if low and not prev:
            self.get_logger().error(f"battery low: {vehicle}")

    def _on_car(self, msg: Odometry) -> None:
        # Twist is in the car frame; covariance[0] < 0 means no velocity (see convert helper).
        car = car_estimate_from_odom(msg)
        with self.lock:
            self.car = car

    def _snapshot(self) -> tuple[State | None, PoseStamped | None]:
        with self.lock:
            return self.state, self.pose

    def _is_preempted(self) -> bool:
        with self.lock:
            return self._goal_gen != self._active_gen

    def _ready(self, name: str) -> GoalResponse:
        """Accept a goal (preempting any active goal), unless battery_low_fraction is unset."""
        try:
            self._battery_limit()
            if name == "follow_car":
                self._distance_gains()
        except (ValueError, TypeError, ParameterUninitializedException) as exc:
            self.get_logger().error(f"{name}: rejected, {exc}")
            return GoalResponse.REJECT
        if self.busy:
            self.get_logger().info(f"{name}: accepted, preempting active goal")
        return GoalResponse.ACCEPT

    def _on_goal(self, _: HoverAt.Goal) -> GoalResponse:
        return self._ready("hover_at")

    def _on_follow_goal(self, _: FollowCar.Goal) -> GoalResponse:
        return self._ready("follow_car")

    # --- helpers --------------------------------------------------------------------
    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _call(
        self,
        cli: Client,
        req: SetMode.Request | CommandBool.Request | CommandTOL.Request | MessageInterval.Request,
        timeout_s: float = 5.0,
    ) -> (
        SetMode.Response
        | CommandBool.Response
        | CommandTOL.Response
        | MessageInterval.Response
        | None
    ):
        if not cli.wait_for_service(timeout_sec=timeout_s):
            return None
        fut = cli.call_async(req)
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        done.wait(timeout_s)
        return fut.result() if fut.done() else None

    def _sleep(self, s: float) -> None:
        self.get_clock().sleep_for(rclpy.duration.Duration(seconds=s))

    def _wait(
        self,
        goal: ServerGoalHandle,
        phase: str,
        pred: Callable[[], bool],
        timeout_s: float,
        fb_dist: Callable[[], float] | None = None,
        tick: Callable[[], None] | None = None,
        fb_type: type[HoverAt.Feedback] | type[FollowCar.Feedback] = HoverAt.Feedback,
    ) -> None:
        """Wait on the ROS clock until pred() holds; publish feedback; raise on cancel or timeout."""
        fb = fb_type(phase=phase)
        self._log_phase(phase)
        t_end = self._now_s() + timeout_s
        while rclpy.ok():
            if self._is_preempted():
                raise Preempted(f"{phase}: preempted")
            if goal.is_cancel_requested or self._land_requested:
                raise Aborted(f"{phase}: canceled")
            self._raise_if_battery()
            if tick:
                tick()
            if pred():
                return
            if self._now_s() > t_end:
                raise Aborted(f"{phase}: timeout after {timeout_s:.0f} s")
            fb.distance_m = fb_dist() if fb_dist else float("nan")
            self._fill_feedback(fb)
            goal.publish_feedback(fb)
            self._sleep(1.0 / self.get_parameter("setpoint_rate_hz").value)
        raise Aborted(f"{phase}: shutdown")

    def _log_phase(self, phase: str) -> None:
        """Log a phase once when it starts; feedback carries the rest (the action topic, not the log)."""
        if phase != self.last_phase:
            self.last_phase = phase
            self.get_logger().info(f"phase {phase}")

    def _land(
        self,
        goal: ServerGoalHandle,
        fb_type: type[HoverAt.Feedback] | type[FollowCar.Feedback] = HoverAt.Feedback,
    ) -> bool:
        self._log_phase("LAND")
        self.landing = True
        self._set_phase(FlightPhase.IDLE)
        self._call(self.cli_mode, SetMode.Request(custom_mode="LAND"))
        t_end = self._now_s() + self.get_parameter("phase_timeout_s").value
        while rclpy.ok() and self._now_s() < t_end:
            st, _ = self._snapshot()
            if st and not st.armed:
                self.landing = False
                return True
            fb = fb_type(phase="LAND", distance_m=float("nan"))
            self._fill_feedback(fb)
            goal.publish_feedback(fb)
            self._sleep(0.5)
        self.landing = False
        return False

    def _connect(
        self,
        goal: ServerGoalHandle,
        t_phase: float,
        fb_type: type[HoverAt.Feedback] | type[FollowCar.Feedback],
    ) -> None:
        self._wait(
            goal,
            "CONNECT",
            lambda: (self._snapshot()[0] or State()).connected,
            t_phase,
            fb_type=fb_type,
        )
        if not self.rates_set:
            hz = self.get_parameter("pose_rate_hz").value
            self.rates_set = all(
                (
                    r := self._call(
                        self.cli_interval, MessageInterval.Request(message_id=m, message_rate=hz)
                    )
                )
                and r.success
                for m in (LOCAL_POSITION_NED, ATTITUDE_QUATERNION)
            )
        self._wait(
            goal, "CONNECT", lambda: self._snapshot()[1] is not None, t_phase, fb_type=fb_type
        )

    def _arm(
        self, goal: ServerGoalHandle, fb_type: type[HoverAt.Feedback] | type[FollowCar.Feedback]
    ) -> None:
        def try_arm() -> None:
            st, _ = self._snapshot()
            if st.mode != "GUIDED":
                self._call(self.cli_mode, SetMode.Request(custom_mode="GUIDED"))
            elif not st.armed:
                self._arm_commanded = True
                self._call(self.cli_arm, CommandBool.Request(value=True))
                self._sleep(2.0)  # arming waits for the EKF; do not flood the autopilot

        self._wait(
            goal,
            "ARM",
            lambda: self._snapshot()[0].armed and self._snapshot()[0].mode == "GUIDED",
            self.get_parameter("arm_timeout_s").value,
            tick=try_arm,
            fb_type=fb_type,
        )

    def _takeoff(
        self,
        goal: ServerGoalHandle,
        height_m: float,
        t_phase: float,
        fb_type: type[HoverAt.Feedback] | type[FollowCar.Feedback],
        fb_dist: Callable[[], float] | None = None,
    ) -> None:
        radius = self.get_parameter("arrive_radius_m").value
        st, pose = self._snapshot()
        if (
            st is not None
            and st.armed
            and st.mode == "GUIDED"
            and pose is not None
            and pose.pose.position.z > radius
        ):
            return
        r = self._call(self.cli_takeoff, CommandTOL.Request(altitude=float(height_m)))
        if not (r and r.success):
            raise Aborted("TAKEOFF: rejected")

        def height_reached() -> bool:
            _, pose = self._snapshot()
            return pose is not None and pose.pose.position.z > height_m - radius

        self._wait(goal, "TAKEOFF", height_reached, t_phase, fb_dist=fb_dist, fb_type=fb_type)

    # --- phase, lifecycle, feedback -------------------------------------------------
    def _battery_limit(self) -> float:
        """The low-battery fraction. Unset or outside (0, 1] is rejected."""
        value = self.get_parameter("battery_low_fraction").value
        if value is None or not math.isfinite(value) or not (0.0 < value <= 1.0):
            raise ValueError("battery_low_fraction must be in (0, 1]")
        return float(value)

    def _battery_which(self) -> str | None:
        with self.lock:
            uav, ugv = self.uav_low, self.ugv_low
        if uav and ugv:
            return "both"
        if uav:
            return "uav"
        if ugv:
            return "ugv"
        return None

    def _raise_if_battery(self) -> None:
        which = self._battery_which()
        if which and not self.landing:
            raise BatteryLow(f"battery low: {which}")

    def _fill_feedback(self, fb: HoverAt.Feedback | FollowCar.Feedback) -> None:
        with self.lock:
            fb.track_lost = self.track_lost
            fb.uav_battery_low = self.uav_low
            fb.ugv_battery_low = self.ugv_low

    def _distance_gains(self) -> law.FollowGains:
        """Trail and height for feedback distance. The unused gains are not the command."""
        trail = list(self.get_parameter("follow.trail_m").value or [])
        if not trail or len(trail) % 2:
            raise ValueError("follow.trail_m must hold (speed, distance) pairs")
        height = self.get_parameter("follow.height_m").value
        if height is None or not math.isfinite(height) or height <= 0.0:
            raise ValueError("follow.height_m must be finite and positive")
        return law.FollowGains(
            kp=1.0,
            kff=0.0,
            kz=1.0,
            height_m=float(height),
            v_max=1.0,
            vz_max=1.0,
            k_yaw=0.0,
            yaw_rate_max=1.0,
            trail=tuple(zip(trail[0::2], trail[1::2], strict=False)),
        )

    def _set_phase(
        self,
        mode: str,
        target: PoseStamped | None = None,
        *,
        phase: str = "",
        velocity: Twist | None = None,
    ) -> None:
        self.phase_pub.publish(
            str(getattr(mode, "value", mode)), target, phase=phase, velocity=velocity
        )

    def _transition(self, node: str, transition: int) -> bool:
        """Move one managed node. A node already in the destination state is left there."""
        get_cli, change_cli = self.life[node]
        st = self._call(get_cli, GetState.Request())
        if st is None:
            return False
        sid = st.current_state.id
        if (
            transition == Transition.TRANSITION_CONFIGURE
            and sid != LifeState.PRIMARY_STATE_UNCONFIGURED
        ):
            return sid in (LifeState.PRIMARY_STATE_INACTIVE, LifeState.PRIMARY_STATE_ACTIVE)
        if transition == Transition.TRANSITION_ACTIVATE and sid == LifeState.PRIMARY_STATE_ACTIVE:
            return True
        if transition == Transition.TRANSITION_DEACTIVATE and sid != LifeState.PRIMARY_STATE_ACTIVE:
            return True
        req = ChangeState.Request()
        req.transition.id = transition
        resp = self._call(change_cli, req)
        return bool(resp and resp.success)

    def _bring_up(self) -> None:
        """Publish idle, then configure and activate the detector and the setpoint controller."""
        self._set_phase(FlightPhase.IDLE)
        for node in MANAGED:
            if not self._transition(node, Transition.TRANSITION_CONFIGURE):
                raise Aborted(f"{node}: configure failed")
            self.get_logger().info(f"{node} configured")
            if not self._transition(node, Transition.TRANSITION_ACTIVATE):
                raise Aborted(f"{node}: activate failed")
            self.get_logger().info(f"{node} activated")

    def _bring_down(self) -> None:
        """Stop setpoints, then deactivate the setpoint controller and the detector."""
        self._set_phase(FlightPhase.IDLE)
        for node in reversed(MANAGED):
            if not self._transition(node, Transition.TRANSITION_DEACTIVATE):
                self.get_logger().error(f"{node}: deactivate failed")
            else:
                self.get_logger().info(f"{node} deactivated")

    def _released(self) -> bool:
        st, _ = self._snapshot()
        return not (st and st.armed and st.mode == "GUIDED")

    def _finish_battery(
        self,
        goal: ServerGoalHandle,
        result: HoverAt.Result | FollowCar.Result,
        exc: BatteryLow,
        flying: bool,
        fb_type: type[HoverAt.Feedback] | type[FollowCar.Feedback],
    ) -> None:
        result.success, result.message = False, str(exc)
        if flying:
            landed = self._land(goal, fb_type)
            result.message += "; landed" if landed else "; land timeout"
        goal.abort()

    def _hover_in_place(self) -> None:
        """Hold stationary at the quad's current pose when a goal finishes."""
        _, pose = self._snapshot()
        if pose is not None:
            self._set_phase(SetpointMode.POSE, pose, phase="HOVER")

    def _run_program(
        self,
        goal: ServerGoalHandle,
        program: GoalProgram,
        result: HoverAt.Result | FollowCar.Result,
        fb_type: type[HoverAt.Feedback] | type[FollowCar.Feedback],
    ) -> HoverAt.Result | FollowCar.Result:
        """Claim a generation slot so any active goal preempts, then serialize execution."""
        with self.lock:
            self._goal_gen += 1
            my_gen = self._goal_gen
        with self._exec_lock:
            return self._run_program_locked(goal, program, result, fb_type, my_gen)

    def _run_program_locked(  # noqa: C901, PLR0912, PLR0915
        self,
        goal: ServerGoalHandle,
        program: GoalProgram,
        result: HoverAt.Result | FollowCar.Result,
        fb_type: type[HoverAt.Feedback] | type[FollowCar.Feedback],
        my_gen: int,
    ) -> HoverAt.Result | FollowCar.Result:
        """Execute one GoalProgram exclusively under _exec_lock."""
        with self.lock:
            self._active_gen = my_gen
            if self._goal_gen != my_gen:
                result.success, result.message = False, f"{program.initial_phase}: preempted"
                # An executing goal can only succeed or abort unless a cancel was requested.
                goal.abort()
                return result
        with self.lock:
            self.busy = True
            self._active_goal = goal
            self._land_requested = False
            self.landing = False
            self.following = program.name == "follow_car"
        self.last_phase = None
        self._sync_rover_arm()
        t_phase = float(self.get_parameter("phase_timeout_s").value)
        radius = float(self.get_parameter("arrive_radius_m").value)
        flying = False
        preempted = False
        hovering_after_done = False

        def follow_dist() -> float:
            with self.lock:
                pose, car, gains = self.pose, self.car, self.distance_gains
            if pose is None or car is None or gains is None:
                return float("nan")
            sx, sy = law.viewing_setpoint(car[0], gains)
            return math.hypot(sx - pose.pose.position.x, sy - pose.pose.position.y)

        try:
            self._raise_if_battery()
            if self.following:
                self.distance_gains = self._distance_gains()
            self._connect(goal, t_phase, fb_type)
            self._bring_up()
            self._arm(goal, fb_type)
            flying = True
            self._takeoff(goal, program.climb_height_m, t_phase, fb_type)

            phase = program.initial_phase
            phase_start_s = self._now_s()
            last_directive = None
            rate_hz = float(self.get_parameter("setpoint_rate_hz").value)

            while rclpy.ok():
                if self._is_preempted():
                    preempted = True
                    raise Preempted(f"{phase}: preempted")
                if goal.is_cancel_requested or self._land_requested:
                    raise Aborted(f"{phase}: canceled")
                self._raise_if_battery()
                if self._released():
                    raise Released(f"{phase}: quad left GUIDED or disarmed")
                self._sync_rover_arm()

                now_s = self._now_s()
                ctx = GoalContext(
                    now_s=now_s,
                    phase_elapsed_s=now_s - phase_start_s,
                    pose=self._snapshot()[1],
                    arrive_radius_m=radius,
                    follow_distance_m=follow_dist,
                )
                outcome = program.tick(phase, ctx)
                if outcome.phase != phase:
                    phase = outcome.phase
                    phase_start_s = now_s
                    self._log_phase(phase)
                else:
                    self._log_phase(phase)

                if outcome.setpoint != last_directive:
                    last_directive = outcome.setpoint
                    self._set_phase(
                        outcome.setpoint.mode.value,
                        outcome.setpoint.target,
                        phase=phase,
                        velocity=outcome.setpoint.velocity,
                    )

                if outcome.done:
                    hovering_after_done = True
                    self._hover_in_place()
                    result.success = True
                    result.message = f"{phase}: complete (hovering)"
                    goal.succeed()
                    return result

                if outcome.timeout_s is not None and (now_s - phase_start_s) > outcome.timeout_s:
                    raise Aborted(f"{phase}: timeout after {outcome.timeout_s:.0f} s")

                fb = fb_type(phase=phase, distance_m=outcome.distance_m)
                self._fill_feedback(fb)
                goal.publish_feedback(fb)
                self._sleep(1.0 / rate_hz)

            raise Aborted(f"{phase}: shutdown")
        except Preempted as exc:
            preempted = True
            result.success, result.message = False, str(exc)
            if rclpy.ok():
                goal.abort()  # EXECUTING -> CANCELED is not a legal rcl_action transition
        except Released as exc:
            result.success, result.message = False, str(exc)
            if rclpy.ok():
                goal.abort()
        except BatteryLow as exc:
            self._finish_battery(goal, result, exc, flying, fb_type)
        except (Aborted, ValueError) as exc:
            result.success, result.message = False, str(exc)
            if flying and rclpy.ok():
                landed = self._land(goal, fb_type)
                result.message += "; landed" if landed else "; land timeout"
            if rclpy.ok():
                goal.canceled() if goal.is_cancel_requested else goal.abort()
        finally:
            with self.lock:
                self.following = False
                self.distance_gains = None
                if self._active_goal is goal:
                    self._active_goal = None
                    self.busy = False
            if rclpy.ok():
                if not preempted and not hovering_after_done:
                    self._bring_down()
                self._sync_rover_arm()
        if rclpy.ok():
            self.get_logger().info(result.message)
        return result

    def _on_land_srv(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        """Command LAND from post-goal HOVER or interrupt an active goal; no-op on ground."""
        with self.lock:
            if self.busy:
                self._land_requested = True
                res.success, res.message = True, "land requested"
                return res
        st, _ = self._snapshot()
        if st is None or not st.armed:
            res.success, res.message = True, "already on ground"
            return res
        self._log_phase("LAND")
        self.landing = True
        self._set_phase(FlightPhase.IDLE)
        self._call(self.cli_mode, SetMode.Request(custom_mode="LAND"))
        t_end = self._now_s() + float(self.get_parameter("phase_timeout_s").value)
        landed = False
        while rclpy.ok() and self._now_s() < t_end:
            cur_st, _ = self._snapshot()
            if cur_st and not cur_st.armed:
                landed = True
                break
            self._sleep(0.5)
        self.landing = False
        self._bring_down()
        res.success = landed
        res.message = "LAND: disarmed" if landed else "LAND: timeout"
        return res

    def emergency_shutdown(self, timeout_s: float = 45.0) -> None:
        """Land and wait for disarm when connected; best-effort burst if no link."""
        if self._shutdown_done:
            return
        self._shutdown_done = True
        st, _ = self._snapshot()
        if st is not None and not st.armed and not self._arm_commanded:
            return
        # LAND over raw MAVLink first, while mavlink-router still runs: in the field the
        # router's UART is the only path to the autopilot, and mavros may already be gone.
        send_raw_land_burst()
        if st is not None and st.connected and rclpy.ok():
            try:
                self._set_phase(FlightPhase.IDLE)
                self._publish_rover_arm(RoverArmCommand.DISARM)
                self._call(self.cli_mode, SetMode.Request(custom_mode="LAND"))
                deadline = time.monotonic() + timeout_s
                while time.monotonic() < deadline and rclpy.ok():
                    cur, _ = self._snapshot()
                    if cur is not None and not cur.armed:
                        self._bring_down()
                        return
                    if cur is None or not cur.connected:
                        break
                    time.sleep(0.2)
            except Exception:
                pass
        send_raw_land_burst()

    # --- hover goal -----------------------------------------------------------------
    def _execute(self, goal: ServerGoalHandle) -> HoverAt.Result:
        target = goal.request.target
        if (
            target.pose.orientation.x
            == target.pose.orientation.y
            == target.pose.orientation.z
            == target.pose.orientation.w
            == 0.0
        ):
            _, pose = self._snapshot()
            if pose is not None:
                target.pose.orientation = pose.pose.orientation
        t_phase = float(self.get_parameter("phase_timeout_s").value)
        prog = HoverAtProgram(target, goal.request.hold_s, phase_timeout_s=t_phase)
        return self._run_program(goal, prog, HoverAt.Result(), HoverAt.Feedback)

    # --- follow goal ----------------------------------------------------------------
    def _execute_follow(self, goal: ServerGoalHandle) -> FollowCar.Result:
        t_phase = float(self.get_parameter("phase_timeout_s").value)
        height_m = float(self._distance_gains().height_m)
        prog = FollowCarProgram(goal.request.duration_s, height_m, phase_timeout_s=t_phase)
        return self._run_program(goal, prog, FollowCar.Result(), FollowCar.Feedback)


def main() -> None:
    """Run the goal server on a multithreaded executor."""
    rclpy.init()
    node = UavGoalServer()
    atexit.register(node.emergency_shutdown)
    ex = MultiThreadedExecutor(num_threads=max(4, os.cpu_count() or 4))
    ex.add_node(node)
    landing = threading.Event()

    def _land_then_stop() -> None:
        node.emergency_shutdown()
        rclpy.try_shutdown()

    def _on_signal(_signum: int, _frame: object) -> None:
        # Land on a worker thread so the executor keeps delivering mavros state; the
        # first SIGINT/SIGTERM starts it, later ones are ignored until it finishes.
        if not landing.is_set():
            landing.set()
            threading.Thread(target=_land_then_stop, name="land_on_shutdown").start()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.emergency_shutdown()
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
