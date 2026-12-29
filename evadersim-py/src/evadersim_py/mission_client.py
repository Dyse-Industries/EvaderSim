"""ROS 2 / MAVROS flight helpers for SITL scenario execution."""

from __future__ import annotations

import contextlib
import logging
import threading
import time
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import Any

log = logging.getLogger(__name__)

GOAL_WAIT_S = 180.0
UAV_GOAL_DIAGNOSTIC = "/uav/goal_server: goal"
FOLLOW_ARMED_PHASES = ("TAKEOFF", "FOLLOW")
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


TRACK_LOCKED = 1  # evader_interfaces/TrackStatus.LOCKED


class LockHold:
    """Track whether ``FollowRover`` feedback ``track_state`` holds ``LOCKED`` without dropping to ``LOST``."""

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


class MissionClient:
    """Goal clients, ``FollowRover`` feedback, and the quad goal server's ``/diagnostics`` phase."""

    def __init__(self, node: Any) -> None:
        """Initialize the action clients and subscriptions."""
        from action_msgs.msg import GoalStatus
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import PoseStamped
        from mavros_msgs.msg import State
        from rclpy.action import ActionClient
        from std_srvs.srv import Trigger

        from evader_interfaces.action import (
            UavFollow,
            UavGuided,
            UavHover,
            UgvAuto,
            UgvGuided,
            UgvManual,
        )
        from evader_interfaces.srv import CancelGoal

        self.node = node
        self.connected = False
        self.armed = False
        self.follow_phase = ""
        self.follow_entered_sim_s: float | None = None
        self.uav_goal_phase = ""
        self.uav_goal_phase_s = -1.0
        self.goal_active = False
        self.done = False
        self.goal_status: int | None = None
        self.lock = LockHold()
        self._GoalStatus = GoalStatus
        self._FollowRover = UavFollow
        self._HoverAt = UavHover
        self._UavGuided = UavGuided
        self._DriveTrajectory = UgvManual
        self._UgvGuided = UgvGuided
        self._UgvAuto = UgvAuto
        self._CancelGoal = CancelGoal
        self._PoseStamped = PoseStamped
        self.uav_pose: Any = None
        self._goal_handle: Any = None

        self._drive_handle: Any = None
        self.drive_done = False
        self.drive_status: int | None = None
        self._drive_client = ActionClient(node, UgvManual, "/ugv/goal_server/manual")
        self._ugv_guided_client = ActionClient(node, UgvGuided, "/ugv/goal_server/guided")
        self._ugv_auto_client = ActionClient(node, UgvAuto, "/ugv/goal_server/auto")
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

        self._client = ActionClient(node, UavFollow, "/uav/goal_server/follow")
        self._hover_client = ActionClient(node, UavHover, "/uav/goal_server/hover")
        self._uav_guided_client = ActionClient(node, UavGuided, "/uav/goal_server/guided")
        self._land_client = node.create_client(Trigger, "/uav/goal_server/land")
        self._uav_cancel_client = node.create_client(CancelGoal, "/uav/goal_server/cancel")
        self._ugv_cancel_client = node.create_client(CancelGoal, "/ugv/goal_server/cancel")
        self._Trigger = Trigger
        node.create_subscription(State, "/uav/mavros/state", self._on_uav_state, 10)
        node.create_subscription(
            PoseStamped,
            "/uav/mavros/local_position/pose",
            self._on_uav_pose,
            qos_profile_sensor_data,
        )
        node.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)

    def _on_uav_state(self, msg: Any) -> None:
        self.connected = bool(msg.connected)
        self.armed = bool(msg.armed)

    def _on_uav_pose(self, msg: Any) -> None:
        self.uav_pose = msg

    def _on_diagnostics(self, msg: Any) -> None:
        for status in msg.status:
            if status.name != UAV_GOAL_DIAGNOSTIC:
                continue
            for kv in status.values:
                if kv.key == "goal_phase":
                    self.uav_goal_phase = str(kv.value)
                    self.uav_goal_phase_s = clock_s(self.node)

    def _on_follow_feedback(self, msg: Any) -> None:
        """Record the lock, and the first time the quad is in FOLLOW with the rover LOCKED."""
        self.follow_phase = str(msg.feedback.phase)
        track_state = int(msg.feedback.track_state)
        if (
            self.follow_phase == "FOLLOW"
            and track_state == TRACK_LOCKED
            and self.follow_entered_sim_s is None
        ):
            self.follow_entered_sim_s = clock_s(self.node)
        self.lock.observe(track_state)

    def start(self, duration_s: float = 0.0, timeout_s: float = 30.0) -> bool:
        """Send ``FollowRover`` and wait for acceptance. ``duration_s`` 0 follows until canceled."""
        if not self._client.wait_for_server(timeout_sec=timeout_s):
            return False
        self.follow_phase = ""
        self.follow_entered_sim_s = None
        self.done = False
        self.goal_status = None
        fut = self._client.send_goal_async(
            self._FollowRover.Goal(duration_s=float(duration_s)),
            feedback_callback=self._on_follow_feedback,
        )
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
        self.done = False
        self.goal_status = None
        fut = self._hover_client.send_goal_async(goal)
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

    def start_drive(
        self,
        x: Sequence[float],
        y: Sequence[float],
        speed_mps: float = 0.0,
        initial_course_rad: float = 0.0,
        timeout_s: float = 30.0,
    ) -> bool:
        """Send ``UgvManual`` waypoints. The goal server puts ArduRover in MANUAL and arms."""
        _ = initial_course_rad
        if not self._drive_client.wait_for_server(timeout_sec=timeout_s):
            return False
        goal = self._DriveTrajectory.Goal()
        goal.x = [float(value) for value in x]
        goal.y = [float(value) for value in y]
        goal.speed_mps = float(speed_mps)
        self.drive_done = False
        self.drive_status = None
        fut = self._drive_client.send_goal_async(goal)
        if not wait_clock(self.node, fut.done, timeout_s):
            return False
        gh = fut.result()
        if gh is None or not gh.accepted:
            return False
        self._drive_handle = gh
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

    @property
    def has_drive(self) -> bool:
        """True once a ``DriveTrajectory`` goal has been accepted."""
        return self._drive_handle is not None

    def drive_canceled(self) -> bool:
        """True when the drive result is ``STATUS_CANCELED``."""
        return self.drive_status == int(self._GoalStatus.STATUS_CANCELED)

    def cancel_uav(self) -> None:
        """Cancel the active follow or hover goal. The server keeps the quad."""
        if self._goal_handle is not None and self.goal_active:
            self._goal_handle.cancel_goal_async()

    def cancel_drive(self) -> None:
        """Cancel the active drive goal. The server keeps the rover."""
        if self._drive_handle is not None and not self.drive_done:
            self._drive_handle.cancel_goal_async()

    def land_uav(self, timeout_s: float = 60.0) -> bool:
        """Request LAND via ``/uav/goal_server/land`` and wait until disarmed."""
        if not self.armed:
            return True
        if not self._land_client.wait_for_service(timeout_sec=10.0):
            return False
        fut = self._land_client.call_async(self._Trigger.Request())
        if not wait_clock(self.node, fut.done, timeout_s):
            return False
        return wait_clock(self.node, lambda: not self.armed, timeout_s)

    def wait_servers(self, timeout_s: float) -> bool:
        """Quad FCU connected and UAV/UGV AP-mode action servers up."""
        clients = (
            self._client,
            self._hover_client,
            self._uav_guided_client,
            self._drive_client,
            self._ugv_guided_client,
            self._ugv_auto_client,
        )
        return wait_clock(self.node, lambda: self.connected, timeout_s) and all(
            c.wait_for_server(timeout_sec=timeout_s) for c in clients
        )


def arm_start(flight: MissionClient, timeout_s: float = 120.0) -> bool:
    """Wait until ``FollowRover`` feedback reports a phase that follows arming."""
    return wait_clock(flight.node, lambda: flight.follow_phase in FOLLOW_ARMED_PHASES, timeout_s)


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
