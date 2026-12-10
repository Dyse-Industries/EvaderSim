"""ROS 2 / MAVROS flight helpers for SITL scenario execution."""

from __future__ import annotations

import contextlib
import logging
import os
import threading
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

log = logging.getLogger(__name__)

GOAL_WAIT_S = 180.0
LAND_LIMIT_S = 240.0
TAKEOFF_Z_M = 1.5
TAKEOFF_CLIMB_S = 30.0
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
    """Poll ``pred`` at 10 Hz until True or ``limit_s`` elapses."""
    end = time.monotonic() + limit_s
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.1)
    return False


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


def battery_param() -> float:
    """Read ``BATTERY_LOW_FRACTION`` from env (default 1.0)."""
    return float(os.environ.get("BATTERY_LOW_FRACTION", "1.0"))


def set_battery(node: Any, fraction: float) -> None:
    """Set ``battery_low_fraction`` on ``/uav/goal_server``."""
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters

    cli = node.create_client(SetParameters, "/uav/goal_server/set_parameters")
    if not cli.wait_for_service(timeout_sec=5.0):
        return
    req = SetParameters.Request(
        parameters=[
            Parameter(
                name="battery_low_fraction",
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE, double_value=float(fraction)
                ),
            )
        ]
    )
    fut = cli.call_async(req)
    end = time.monotonic() + 5.0
    while not fut.done() and time.monotonic() < end:
        time.sleep(0.05)


class Flight:
    """Monitor ``FollowCar`` action + ``/uav/mavros/state`` and ``/uav/mavros/extended_state``."""

    def __init__(self, node: Any, duration_s: float = 240.0) -> None:
        """Initialize FollowCar action client and MAVROS/track subscriptions."""
        from action_msgs.msg import GoalStatus
        from mavros_msgs.msg import ExtendedState, State
        from rclpy.action import ActionClient
        from std_srvs.srv import Trigger

        from evader_interfaces.action import FollowCar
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
        self._goal_handle: Any = None

        self._client = ActionClient(node, FollowCar, "/uav/goal_server/follow_car")
        self._cancel_cli = node.create_client(Trigger, "/uav/mission/cancel_and_land")
        node.create_subscription(State, "/uav/mavros/state", self._on_uav_state, 10)
        node.create_subscription(ExtendedState, "/uav/mavros/extended_state", self._on_ext, 10)
        node.create_subscription(State, "/ugv/mavros/state", self._on_ugv_state, 10)
        node.create_subscription(TrackStatus, "/ugv/track_status", self._on_track, 10)

    def _on_uav_state(self, msg: Any) -> None:
        self.connected = bool(msg.connected)
        self.armed = bool(msg.armed)
        self.mode = str(msg.mode)

    def _on_ext(self, msg: Any) -> None:
        self.landed_state = int(msg.landed_state)

    def _on_ugv_state(self, msg: Any) -> None:
        self.rover_armed = bool(msg.armed)

    def _on_track(self, msg: Any) -> None:
        self.lock.observe(int(msg.state))

    def start(self, timeout_s: float = 30.0) -> bool:
        """Send ``FollowCar`` goal and wait for acceptance."""
        if not self._client.wait_for_server(timeout_sec=timeout_s):
            return False
        fut = self._client.send_goal_async(self._FollowCar.Goal(duration_s=self.duration_s))
        end = time.monotonic() + timeout_s
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        if not fut.done():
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

    def cancel_and_land(self, timeout_s: float = 10.0) -> bool:
        """Request ``/uav/mission/cancel_and_land``."""
        from std_srvs.srv import Trigger

        if not self._cancel_cli.wait_for_service(timeout_sec=timeout_s):
            return False
        fut = self._cancel_cli.call_async(Trigger.Request())
        end = time.monotonic() + timeout_s
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        return bool(fut.done() and fut.result() is not None and fut.result().success)


def _mavros_call(cli: Any, req: Any, timeout_s: float = 10.0) -> Any:
    if not cli.wait_for_service(timeout_sec=timeout_s):
        return None
    fut = cli.call_async(req)
    end = time.monotonic() + timeout_s
    while not fut.done() and time.monotonic() < end:
        time.sleep(0.05)
    return fut.result() if fut.done() else None


def ensure_ugv_armed(node: Any, flight: Flight, timeout_s: float = 30.0) -> bool:
    """Ensure ``/ugv/mavros`` is armed."""
    from mavros_msgs.srv import CommandBool

    if flight.rover_armed:
        return True
    cli = node.create_client(CommandBool, "/ugv/mavros/cmd/arming")
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        res = _mavros_call(cli, CommandBool.Request(value=True), timeout_s=5.0)
        if (
            res is not None
            and getattr(res, "success", False)
            and wait_flag(lambda: flight.rover_armed, 5.0)
        ):
            return True
        time.sleep(0.5)
    return False


def arm_start(flight: Flight, timeout_s: float = 120.0) -> bool:
    """Wait until the quad is connected and armed."""
    return wait_flag(lambda: flight.connected and flight.armed, timeout_s)


def wait_disarm(flight: Flight, limit_s: float = LAND_LIMIT_S) -> bool:
    """Wait until the quad disarms."""
    return wait_flag(lambda: not flight.armed, limit_s)


def link(run_json: Path, timeout_s: float = 120.0) -> dict[str, Any]:
    """Smoke check: wait for both MAVROS FCU links, arm/disarm GUIDED, and write ``run.json``."""
    import rclpy
    from mavros_msgs.msg import State
    from mavros_msgs.srv import CommandBool, SetMode
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    node = rclpy.create_node("smoke_link")
    state: dict[str, Any] = {"uav": None, "ugv": None}
    node.create_subscription(State, "/uav/mavros/state", lambda m: state.__setitem__("uav", m), 10)
    node.create_subscription(State, "/ugv/mavros/state", lambda m: state.__setitem__("ugv", m), 10)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    run: dict[str, Any] = {"step": "link"}
    try:
        if not wait_flag(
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
        if not wait_flag(lambda: state["uav"] is not None and state["uav"].armed, 30.0):
            run["stopped_at"] = "arm"
            _write_json(run_json, run)
            return run
        _mavros_call(arm_cli, CommandBool.Request(value=False))
        wait_flag(lambda: state["uav"] is not None and not state["uav"].armed, 15.0)
        run["step"] = "done"
        run["status_code"] = 0
        _write_json(run_json, run)
        return run
    finally:
        close_node(executor, node)
        rclpy.try_shutdown()
