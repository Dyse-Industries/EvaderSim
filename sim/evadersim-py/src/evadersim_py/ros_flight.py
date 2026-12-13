"""ROS 2 / MAVROS flight helpers for SITL scenario execution."""

from __future__ import annotations

import contextlib
import logging
import math
import threading
import time
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import Any

log = logging.getLogger(__name__)

GOAL_WAIT_S = 180.0
LAND_LIMIT_S = 240.0
TAKEOFF_Z_M = 1.5
TAKEOFF_CLIMB_S = 30.0
CLOCK_START_S = 30.0
TRACK_ACQUIRING = 0
TRACK_LOCKED = 1
TRACK_COASTING = 2
TRACK_LOST = 3


def _write_json(path: str | Path, data: Any) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json_dumps(data), encoding="utf-8")


def json_dumps(data: Any) -> str:
    """Serialize ``data`` with trailing newline."""
    import json

    return json.dumps(data, indent=2) + "\n"


def stamp_s(stamp: Any) -> float:
    """ROS ``Time`` msg to seconds."""
    return stamp.sec + stamp.nsec * 1e-9


def wait_flag(pred: Callable[[], bool], limit_s: float) -> bool:
    """Poll ``pred`` at 10 Hz until True or ``limit_s`` of wall time elapses."""
    end = time.monotonic() + limit_s
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.1)
    return False


def clock_s(node: Any) -> float:
    """Node clock in seconds. Sim time when ``use_sim_time`` is set."""
    return float(node.get_clock().now().nanoseconds) * 1e-9


def wait_clock(node: Any, pred: Callable[[], bool], limit_s: float) -> bool:
    """Poll ``pred`` until it is true or ``limit_s`` elapses on the node clock.

    The sleep only yields the thread. The deadline is the node clock, so a
    real-time factor other than 1 still waits the requested simulation time.
    A clock that does not advance for ``CLOCK_START_S`` of wall time ends the
    wait, so a missing ``/clock`` cannot block the runner.
    """
    start = clock_s(node)
    last = start
    moved_at = time.monotonic()
    while clock_s(node) - start < limit_s:
        if pred():
            return True
        now = clock_s(node)
        wall = time.monotonic()
        if now > last:
            last = now
            moved_at = wall
        elif wall - moved_at >= CLOCK_START_S:
            return False
        time.sleep(0.05)
    return bool(pred())


def clock_is_running(node: Any, wall_s: float = CLOCK_START_S) -> bool:
    """True once the node clock moves. Sim time stays put until ``/clock`` arrives."""
    start = clock_s(node)
    end = time.monotonic() + wall_s
    while time.monotonic() < end:
        if clock_s(node) > start:
            return True
        time.sleep(0.05)
    return False


def create_sim_node(name: str) -> Any:
    """A node whose clock follows ``/clock``."""
    import rclpy
    from rclpy.parameter import Parameter

    return rclpy.create_node(
        name,
        parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
    )


def close_node(executor: Any, node: Any) -> None:
    """Shut down a ROS 2 executor and node cleanly."""
    with contextlib.suppress(Exception):
        executor.shutdown(timeout_sec=1.0)
    with contextlib.suppress(Exception):
        node.destroy_node()


class LockHold:
    """Track whether ``/ugv/track_status`` holds ``LOCKED`` without dropping to ``LOST``."""

    def __init__(self) -> None:
        """Initialize lock-hold state."""
        self.acquired = False
        self.losses = 0
        self._last: int | None = None
        self._frozen = False
        self._samples = 0
        self._locked = 0
        self._lock = threading.Lock()

    def freeze(self) -> None:
        """Freeze lock-hold tracking (e.g. after landing)."""
        with self._lock:
            self._frozen = True

    def observe(self, state: int) -> None:
        """Record one ``TrackStatus.state`` sample (0=IDLE, 1=LOCKED, 2=COASTING, 3=LOST)."""
        with self._lock:
            if self._frozen:
                return
            if self.acquired or state == 1:
                self._samples += 1
                if state == 1:
                    self._locked += 1
            if state == 1:
                self.acquired = True
            elif state == 3 and self._last in (1, 2):
                self.losses += 1
            self._last = state

    on_state = observe

    @property
    def ok(self) -> bool:
        """True when lock was acquired and never lost."""
        with self._lock:
            return self.acquired and self.losses == 0

    def snapshot(self) -> dict[str, Any]:
        """Return summary dict for ``run.json``."""
        with self._lock:
            frac = round(self._locked / self._samples, 3) if self._samples else None
            return {
                "lock_acquired": self.acquired,
                "lock_losses": self.losses,
                "locked_frac": frac,
            }


class Flight:
    """Monitor ``FollowCar`` action + ``/uav/mavros/state`` and ``/uav/mavros/extended_state``."""

    def __init__(self, node: Any, duration_s: float = 240.0) -> None:
        """Initialize FollowCar action client and MAVROS/track subscriptions."""
        from action_msgs.msg import GoalStatus
        from geometry_msgs.msg import PoseStamped
        from mavros_msgs.msg import ExtendedState, State
        from rclpy.action import ActionClient

        from evader_interfaces.action import DriveTrajectory, FollowCar, HoverAt
        from evader_interfaces.msg import TrackStatus

        self.node = node
        self.duration_s = float(duration_s)
        self.connected = False
        self.armed = False
        self.mode = ""
        self.landed_state = 0
        self.rover_armed = False
        self.goal_active = False
        self.done = False
        self.goal_status: int | None = None
        self.lock = LockHold()
        self._GoalStatus = GoalStatus
        self._FollowCar = FollowCar
        self._HoverAt = HoverAt
        self._DriveTrajectory = DriveTrajectory
        self._PoseStamped = PoseStamped
        self.uav_pose: Any = None
        self._goal_handle: Any = None

        self._drive_handle: Any = None
        self.drive_done = False
        self.drive_status: int | None = None
        self._drive_client = ActionClient(
            node, DriveTrajectory, "/ugv/goal_server/drive_trajectory"
        )
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
            qos_profile_sensor_data,
        )
        from std_msgs.msg import Bool

        latch_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._Bool = Bool
        self._latch_pubs = {
            name: node.create_publisher(Bool, f"/operator/{name}_control_latch", latch_qos)
            for name in ("uav", "ugv")
        }

        self._client = ActionClient(node, FollowCar, "/uav/goal_server/follow_car")
        self._hover_client = ActionClient(node, HoverAt, "/uav/goal_server/hover_at")
        node.create_subscription(State, "/uav/mavros/state", self._on_uav_state, 10)
        node.create_subscription(ExtendedState, "/uav/mavros/extended_state", self._on_ext, 10)
        node.create_subscription(
            PoseStamped,
            "/uav/mavros/local_position/pose",
            self._on_uav_pose,
            qos_profile_sensor_data,
        )
        node.create_subscription(State, "/ugv/mavros/state", self._on_ugv_state, 10)
        node.create_subscription(TrackStatus, "/ugv/track_status", self._on_track, 10)

    def _on_uav_state(self, msg: Any) -> None:
        self.connected = bool(msg.connected)
        self.armed = bool(msg.armed)
        self.mode = str(msg.mode)

    def _on_ext(self, msg: Any) -> None:
        self.landed_state = int(msg.landed_state)

    def _on_uav_pose(self, msg: Any) -> None:
        self.uav_pose = msg

    def _on_ugv_state(self, msg: Any) -> None:
        self.rover_armed = bool(msg.armed)

    def _on_track(self, msg: Any) -> None:
        self.lock.observe(int(msg.state))

    def start(self, timeout_s: float = 30.0) -> bool:
        """Send ``FollowCar`` goal and wait for acceptance."""
        if not self._client.wait_for_server(timeout_sec=timeout_s):
            return False
        fut = self._client.send_goal_async(self._FollowCar.Goal(duration_s=self.duration_s))
        if not wait_clock(self.node, fut.done, timeout_s):
            return False
        gh = fut.result()
        if gh is None or not gh.accepted:
            return False
        self._goal_handle = gh
        self.goal_active = True
        res_fut = gh.get_result_async()
        res_fut.add_done_callback(self._on_result)
        return True

    def _on_result(self, fut: Any) -> None:
        try:
            self.goal_status = int(fut.result().status)
        except Exception:
            self.goal_status = None
        self.done = True
        self.goal_active = False

    def set_operator_latch(self, vehicle: str, held: bool) -> None:
        """Publish this vehicle's operator control latch."""
        self._latch_pubs[vehicle].publish(self._Bool(data=bool(held)))

    def start_hover_at(self, z_m: float, hold_s: float = 0.0, timeout_s: float = 30.0) -> bool:
        """Send ``HoverAt`` goal at the quad's current x/y and target z_m."""
        if self.uav_pose is None or not self._hover_client.wait_for_server(timeout_sec=timeout_s):
            return False
        target = self._PoseStamped()
        source = self.uav_pose
        target.header.frame_id = source.header.frame_id
        target.header.stamp.sec = int(source.header.stamp.sec)
        target.header.stamp.nanosec = int(source.header.stamp.nanosec)
        target.pose.position.x = float(source.pose.position.x)
        target.pose.position.y = float(source.pose.position.y)
        target.pose.position.z = float(z_m)
        orientation = source.pose.orientation
        target.pose.orientation.x = float(orientation.x)
        target.pose.orientation.y = float(orientation.y)
        target.pose.orientation.z = float(orientation.z)
        target.pose.orientation.w = float(orientation.w)
        goal = self._HoverAt.Goal(target=target, hold_s=float(hold_s))
        fut = self._hover_client.send_goal_async(goal)
        if not wait_clock(self.node, fut.done, timeout_s):
            return False
        gh = fut.result()
        if gh is None or not gh.accepted:
            return False
        self._goal_handle = gh
        self.goal_active = True
        self.done = False
        res_fut = gh.get_result_async()
        res_fut.add_done_callback(self._on_result)
        return True

    def start_drive(
        self,
        x: Sequence[float],
        y: Sequence[float],
        v: Sequence[float],
        initial_course_rad: float,
        timeout_s: float = 30.0,
    ) -> bool:
        """Send ``DriveTrajectory``. The goal server arms the car."""
        if not self._drive_client.wait_for_server(timeout_sec=timeout_s):
            return False
        goal = self._DriveTrajectory.Goal()
        goal.x = [float(value) for value in x]
        goal.y = [float(value) for value in y]
        goal.v = [float(value) for value in v]
        goal.initial_course_rad = float(initial_course_rad)
        fut = self._drive_client.send_goal_async(goal)
        if not wait_clock(self.node, fut.done, timeout_s):
            return False
        gh = fut.result()
        if gh is None or not gh.accepted:
            return False
        self._drive_handle = gh
        self.drive_done = False
        gh.get_result_async().add_done_callback(self._on_drive_result)
        return True

    def _on_drive_result(self, fut: Any) -> None:
        try:
            self.drive_status = int(fut.result().status)
        except Exception:
            self.drive_status = None
        self.drive_done = True

    def drive_succeeded(self) -> bool:
        """True when the drive result is ``STATUS_SUCCEEDED``."""
        return self.drive_status == int(self._GoalStatus.STATUS_SUCCEEDED)

    def cancel_goals(self) -> None:
        """Cancel the active follow, hover, and drive goals. The servers keep the vehicles."""
        if self._goal_handle is not None and self.goal_active:
            self._goal_handle.cancel_goal_async()
        if self._drive_handle is not None and not self.drive_done:
            self._drive_handle.cancel_goal_async()


def _mavros_call(cli: Any, req: Any, timeout_s: float = 10.0) -> Any:
    if not cli.wait_for_service(timeout_sec=timeout_s):
        return None
    fut = cli.call_async(req)
    end = time.monotonic() + timeout_s
    while not fut.done() and time.monotonic() < end:
        time.sleep(0.05)
    return fut.result() if fut.done() else None


def arm_start(flight: Flight, timeout_s: float = 120.0) -> bool:
    """Wait until the quad is connected and armed."""
    return wait_clock(flight.node, lambda: flight.connected and flight.armed, timeout_s)


def wait_disarm(flight: Flight, limit_s: float = LAND_LIMIT_S) -> bool:
    """Wait until the quad disarms."""
    return wait_clock(flight.node, lambda: not flight.armed, limit_s)


def enu_drive(
    pose: dict[str, float],
    trajectory: Sequence[Sequence[float]],
    speed_mps: float,
    distance_m: float = 4.0,
) -> tuple[list[float], list[float], list[float], float]:
    """Map north/east samples to a DriveTrajectory in ENU.

    ``trajectory`` rows are ``(north, east)`` or ``(north, east, speed)``. The
    spawn point is prepended. ``x`` is east and ``y`` is north. The course is
    ENU (0 along +x) from the spawn NED yaw. An empty trajectory is one
    ``distance_m`` leg along the spawn heading.
    """
    n0 = float(pose.get("n", 0.0))
    e0 = float(pose.get("e", 0.0))
    yaw = math.radians(float(pose.get("yaw_deg", 0.0)))
    north = [n0]
    east = [e0]
    speeds = [float(speed_mps)]
    for pt in trajectory:
        north.append(float(pt[0]))
        east.append(float(pt[1]))
        speeds.append(float(pt[2]) if len(pt) > 2 else float(speed_mps))
    if len(north) < 2:
        north.append(n0 + float(distance_m) * math.cos(yaw))
        east.append(e0 + float(distance_m) * math.sin(yaw))
        speeds.append(float(speed_mps))
    return east, north, speeds, math.pi / 2.0 - yaw


def wait_companion_health(
    node: Any,
    timeout_s: float = 180.0,
    spin: Callable[[], None] | None = None,
) -> bool:
    """Wait until ``/companion/health`` reports level ok."""
    import json

    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    state = {"level": ""}

    def on_health(msg: Any) -> None:
        try:
            state["level"] = str(json.loads(msg.data).get("level", ""))
        except (json.JSONDecodeError, TypeError, AttributeError):
            state["level"] = ""

    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(String, "/companion/health", on_health, qos)

    def ready() -> bool:
        if spin is not None:
            spin()
        return state["level"] == "ok"

    return wait_clock(node, ready, timeout_s)


def link(run_json: Path, timeout_s: float = 120.0) -> dict[str, Any]:
    """Smoke check: wait for companion health, then both MAVROS links, and write ``run.json``."""
    import rclpy
    from mavros_msgs.msg import State
    from mavros_msgs.srv import CommandBool, SetMode
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    node = create_sim_node("smoke_link")
    state: dict[str, Any] = {"uav": None, "ugv": None}
    node.create_subscription(State, "/uav/mavros/state", lambda m: state.__setitem__("uav", m), 10)
    node.create_subscription(State, "/ugv/mavros/state", lambda m: state.__setitem__("ugv", m), 10)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    run: dict[str, Any] = {"step": "health"}
    try:
        if not clock_is_running(node):
            run["stopped_at"] = "clock"
            _write_json(run_json, run)
            return run
        if not wait_companion_health(node, timeout_s):
            run["stopped_at"] = "health"
            _write_json(run_json, run)
            return run
        run["step"] = "link"
        if not wait_clock(
            node,
            lambda: (
                state["uav"] is not None
                and state["uav"].connected
                and state["ugv"] is not None
                and state["ugv"].connected
            ),
            timeout_s,
        ):
            run["stopped_at"] = "fcu_connect"
            _write_json(run_json, run)
            return run
        mode_cli = node.create_client(SetMode, "/uav/mavros/set_mode")
        arm_cli = node.create_client(CommandBool, "/uav/mavros/cmd/arming")
        _mavros_call(mode_cli, SetMode.Request(custom_mode="GUIDED"))
        _mavros_call(arm_cli, CommandBool.Request(value=True))
        if not wait_clock(node, lambda: state["uav"] is not None and state["uav"].armed, 30.0):
            run["stopped_at"] = "arm"
            _write_json(run_json, run)
            return run
        _mavros_call(arm_cli, CommandBool.Request(value=False))
        wait_clock(node, lambda: state["uav"] is not None and not state["uav"].armed, 15.0)
        run["step"] = "done"
        run["status_code"] = 0
        _write_json(run_json, run)
        return run
    finally:
        close_node(executor, node)
        rclpy.try_shutdown()
