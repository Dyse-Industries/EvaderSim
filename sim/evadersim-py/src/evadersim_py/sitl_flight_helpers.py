"""ROS helpers for FollowCar, arming, battery, and the smoke link check."""

from __future__ import annotations

import json
import logging
import math
import os
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

from evadersim_py.harness_jsonl import write_json

log = logging.getLogger(__name__)

ARM_LIMIT_S = 30
ARM_SETTLE_S = 2.0
LAND_LIMIT_S = 600
LINK_TIMEOUT_S = 300
BATTERY_LOW_FRACTION_DEFAULT = 1.0
# mavlink MAV_STATE: BOOT=1, CALIBRATING=2, STANDBY=3, ACTIVE=4
_MAV_STATE_STANDBY = 3

# evader_interfaces/msg/TrackStatus.msg
TRACK_ACQUIRING = 0
TRACK_LOCKED = 1
TRACK_COASTING = 2
TRACK_LOST = 3

_TRACK_NAMES = {
    TRACK_ACQUIRING: "ACQUIRING",
    TRACK_LOCKED: "LOCKED",
    TRACK_COASTING: "COASTING",
    TRACK_LOST: "LOST",
}
# mavros_msgs/msg/ExtendedState.msg
_LANDED_NAMES = {
    1: "ON_GROUND",
    2: "IN_AIR",
    3: "TAKEOFF",
    4: "LANDING",
}
# evader_interfaces/msg/RoverArmCommand.msg
_ROVER_ARM_NAMES = {
    0: "RELEASE",
    1: "DISARM",
    2: "ARM",
}


class LockHold:
    """Count entry into LOST after the first LOCKED (track lock-hold check).

    Scoring covers follow only. Call ``freeze()`` when the quad enters LAND or the
    mission goes idle so a landing sight gap does not fail the hold check.
    """

    def __init__(self) -> None:
        """Start with no lock acquired and zero losses."""
        self.acquired = False
        self.losses = 0
        self._prev: int | None = None
        self._n_after = 0
        self._n_locked = 0
        self._frozen = False

    def freeze(self) -> None:
        """Stop ingesting; landing / idle sight loss is out of scope."""
        self._frozen = True

    def on_state(self, state: int) -> None:
        """Ingest one /ugv/track_status.state sample."""
        if self._frozen:
            return
        state = int(state)
        if not self.acquired:
            if state == TRACK_LOCKED:
                self.acquired = True
                self._prev = state
            return
        self._n_after += 1
        if state == TRACK_LOCKED:
            self._n_locked += 1
        # COASTING is an expected predict-only gap; only LOST counts as a lock loss.
        if state == TRACK_LOST and self._prev != TRACK_LOST:
            self.losses += 1
        self._prev = state

    def snapshot(self) -> dict[str, Any]:
        """Fields for run.json."""
        locked_frac = None
        if self.acquired and self._n_after:
            locked_frac = round(self._n_locked / self._n_after, 4)
        elif self.acquired:
            locked_frac = 0.0
        return {
            "lock_acquired": self.acquired,
            "lock_losses": self.losses,
            "locked_frac": locked_frac,
        }

    @property
    def ok(self) -> bool:
        """True when lock was acquired and never lost afterward (before freeze)."""
        return self.acquired and self.losses == 0


class TelemetryLogger:
    """Log takeoff/landing, tracking, and rover-arm state transitions."""

    def __init__(self, logger: logging.Logger | None = None) -> None:
        """Initialize transition state and target logger."""
        self._log = logger or log
        self._uav: str | None = None
        self._landed: str | None = None
        self._track: str | None = None
        self._height_m: float | None = None
        self._rover_arm: str | None = None

    def on_uav_state(self, armed: bool, mode: str) -> None:
        """Log UAV armed/mode transitions."""
        curr = f"{'ARMED' if armed else 'DISARMED'}/{(mode or 'UNKNOWN').upper()}"
        if curr == self._uav:
            return
        if self._uav is None:
            self._log.info("uav: %s", curr)
        else:
            self._log.info("uav: %s -> %s", self._uav, curr)
        self._uav = curr

    def on_extended_state(self, landed_state: int) -> None:
        """Log MAVROS ExtendedState landed_state transitions."""
        curr = _LANDED_NAMES.get(int(landed_state))
        if curr is None or curr == self._landed:
            return
        if self._landed is None:
            self._log.info("uav landed: %s", curr)
        else:
            self._log.info("uav landed: %s -> %s", self._landed, curr)
        self._landed = curr

    def on_track_status(self, state: int, height_m: float | None = None, losses: int = 0) -> None:
        """Log /ugv/track_status state transitions."""
        if height_m is not None and math.isfinite(height_m):
            self._height_m = float(height_m)
        curr = _TRACK_NAMES.get(int(state), str(int(state)))
        if curr == self._track:
            return
        details: list[str] = []
        if self._height_m is not None:
            details.append(f"h={self._height_m:.1f}m")
        if losses > 0 or int(state) == TRACK_LOST:
            details.append(f"losses={losses}")
        suffix = f" ({', '.join(details)})" if details else ""
        if self._track is None:
            self._log.info("track: %s%s", curr, suffix)
        else:
            self._log.info("track: %s -> %s%s", self._track, curr, suffix)
        self._track = curr

    def on_rover_arm(self, command: int) -> None:
        """Log /uav/rover_arm_command transitions."""
        curr = _ROVER_ARM_NAMES.get(int(command), str(int(command)))
        if curr == self._rover_arm:
            return
        if self._rover_arm is None:
            self._log.info("rover_arm: %s", curr)
        else:
            self._log.info("rover_arm: %s -> %s", self._rover_arm, curr)
        self._rover_arm = curr

    def status_line(self, step: str) -> str:
        """Format a compact one-line status snapshot for periodic heartbeats."""
        parts = [f"step={step}", f"uav={self._uav or 'UNKNOWN'}"]
        if self._landed is not None:
            parts.append(f"landed={self._landed}")
        if self._height_m is not None:
            parts.append(f"h={self._height_m:.1f}m")
        parts.append(f"track={self._track or 'NONE'}")
        parts.append(f"rover_arm={self._rover_arm or 'NONE'}")
        return "status: " + " ".join(parts)


def wait_flag(flag: Callable[[], bool], timeout_s: float, step_s: float = 0.05) -> bool:
    """Poll a condition until timeout."""
    end = time.time() + timeout_s
    while time.time() < end:
        if flag():
            return True
        time.sleep(step_s)
    return False


def fcu_ready(state: Any) -> bool:
    """True when mavros State is past boot/calibration and reports a flight mode."""
    if state is None or not bool(getattr(state, "connected", False)):
        return False
    status = int(getattr(state, "system_status", 0) or 0)
    if status < _MAV_STATE_STANDBY:
        return False
    mode = str(getattr(state, "mode", "") or "")
    return bool(mode) and mode.upper() != "INITIALISING"


def wait_armed_sticky(
    is_armed: Callable[[], bool], timeout_s: float, settle_s: float = ARM_SETTLE_S
) -> bool:
    """True when armed stays true for settle_s within timeout_s."""
    end = time.time() + timeout_s
    since: float | None = None
    while time.time() < end:
        if is_armed():
            now = time.time()
            if since is None:
                since = now
            elif now - since >= settle_s:
                return True
        else:
            since = None
        time.sleep(0.05)
    return False


def close_node(executor: Any, node: Any) -> None:
    """Stop the executor and the node."""
    import rclpy

    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()


def set_battery(node: Any, fraction: float) -> bool:
    """Write battery_low_fraction on the goal server."""
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters

    cli = node.create_client(SetParameters, "/uav/goal_server/set_parameters")
    if not cli.wait_for_service(timeout_sec=60):
        return False
    param = Parameter()
    param.name = "battery_low_fraction"
    param.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=fraction)
    fut = cli.call_async(SetParameters.Request(parameters=[param]))
    end = time.time() + 15
    while not fut.done() and time.time() < end:
        time.sleep(0.05)
    result = fut.result() if fut.done() else None
    return bool(result and result.results and result.results[0].successful)


def battery_param(node: Any) -> None:
    """Set battery_low_fraction. Defaults to full battery trigger fraction."""
    fraction = os.environ.get("BATTERY_LOW_FRACTION", "")
    value = float(fraction) if fraction else BATTERY_LOW_FRACTION_DEFAULT
    ok = set_battery(node, value)
    log.info(f"battery_low_fraction {value} {'set' if ok else 'not set'}")


class Flight:
    """ROS side of one procedure: mavros state, and the companion mission client."""

    def __init__(self, node: Any) -> None:
        """Subscribe to both vehicles and /uav/mission/state."""
        from mavros_msgs.msg import State
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        self.node = node
        self.uav = None
        self.ugv = None
        self.accepted = None
        self.done = False
        self.goal_phase = ""
        self.message = ""
        self._saw_active = False
        self._start_cli = node.create_client(Trigger, "/uav/mission/start_follow_car")
        self._cancel_cli = node.create_client(Trigger, "/uav/mission/cancel_and_land")
        latch = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(State, "/uav/mavros/state", self._uav, 10)
        node.create_subscription(State, "/ugv/mavros/state", self._ugv, 10)
        node.create_subscription(String, "/uav/mission/state", self._mission, latch)
        node.create_subscription(String, "/uav/mission/goal_phase", self._on_goal_phase, latch)

    def _on_goal_phase(self, msg: Any) -> None:
        self.goal_phase = str(msg.data or "")

    def _uav(self, msg: Any) -> None:
        self.uav = msg

    def _ugv(self, msg: Any) -> None:
        self.ugv = msg

    def _mission(self, msg: Any) -> None:
        state = str(msg.data)
        if state == "active":
            self._saw_active = True
            self.accepted = True
            self.done = False
            if not self.message:
                self.message = "mission active"
            return
        if state == "idle" and self._saw_active and not self.done:
            self.done = True
            if not self.message or self.message == "mission active":
                self.message = "mission idle"
            log.info(f"follow goal finished: {self.message}")

    @property
    def uav_armed(self) -> bool:
        """Whether the quad is armed."""
        return bool(self.uav and self.uav.armed)

    @property
    def ugv_armed(self) -> bool:
        """Whether the car is armed."""
        return bool(self.ugv and self.ugv.armed)

    def _set_duration(self, duration_s: float) -> bool:
        """Write follow_car.duration_s on the mission client before starting."""
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParameters

        cli = self.node.create_client(SetParameters, "/uav/mission/set_parameters")
        if not cli.wait_for_service(timeout_sec=60):
            return False
        param = Parameter()
        param.name = "follow_car.duration_s"
        param.value = ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(duration_s)
        )
        fut = cli.call_async(SetParameters.Request(parameters=[param]))
        end = time.time() + 15
        while not fut.done() and time.time() < end:
            time.sleep(0.05)
        result = fut.result() if fut.done() else None
        return bool(result and result.results and result.results[0].successful)

    def send(self, duration_s: float) -> None:
        """Set duration and ask the mission client to start FollowCar."""
        from std_srvs.srv import Trigger

        if not self._set_duration(duration_s):
            self.accepted, self.done, self.message = False, True, "mission duration not set"
            log.error(self.message)
            return
        if not self._start_cli.wait_for_service(timeout_sec=120):
            self.accepted, self.done, self.message = False, True, "mission start service missing"
            log.error(self.message)
            return
        fut = self._start_cli.call_async(Trigger.Request())
        end = time.time() + 120.0
        while not fut.done() and time.time() < end:
            time.sleep(0.05)
        result = fut.result() if fut.done() else None
        if not (result and result.success):
            self.accepted, self.done, self.message = (
                False,
                True,
                (result.message if result else "mission start failed"),
            )
            log.error(self.message)
            return
        ok = wait_flag(lambda: bool(self.accepted), 120.0)
        if ok:
            log.info("follow goal accepted")
        else:
            self.accepted, self.done, self.message = False, True, "mission did not become active"
            log.error(self.message)

    def cancel(self, reason: str = "cancelled") -> None:
        """Ask the mission client to cancel-and-land."""
        if not self.done:
            if self._cancel_cli.wait_for_service(timeout_sec=5.0):
                from std_srvs.srv import Trigger

                fut = self._cancel_cli.call_async(Trigger.Request())
                end = time.time() + 10.0
                while not fut.done() and time.time() < end:
                    time.sleep(0.05)
                result = fut.result() if fut.done() else None
                log.info(
                    f"follow goal cancel ({reason}): "
                    f"{'ok' if result and result.success else 'failed'}"
                )
            else:
                log.error(f"follow goal cancel ({reason}): cancel service missing")
        if not self.message or self.message == "mission active":
            self.message = reason
        self.done = True


def _mavros_call(node: Any, srv_type: type, name: str, req: Any, timeout_s: float = 10) -> Any:
    """One mavros service call; None on missing service or timeout."""
    cli = node.create_client(srv_type, name)
    if not cli.wait_for_service(timeout_sec=timeout_s):
        return None
    fut = cli.call_async(req)
    end = time.time() + timeout_s
    while not fut.done() and time.time() < end:
        time.sleep(0.05)
    return fut.result() if fut.done() else None


def ensure_ugv_armed(
    node: Any,
    flight: Flight,
    run: dict[str, Any],
    *,
    armed_key: str,
    sent_key: str,
) -> bool:
    """Arm the car and require it to stay armed past calibration races."""
    from mavros_msgs.srv import CommandBool

    if not wait_flag(lambda: fcu_ready(flight.ugv), ARM_LIMIT_S):
        run[armed_key] = False
        run[sent_key] = False
        log.error("ugv FCU not ready to arm")
        return False
    sent = bool(run.get(sent_key))
    end = time.time() + ARM_LIMIT_S
    while time.time() < end:
        if not flight.ugv_armed:
            reply = _mavros_call(
                node, CommandBool, "/ugv/mavros/cmd/arming", CommandBool.Request(value=True)
            )
            sent = sent or bool(reply and reply.success)
            run[sent_key] = sent
        remain = end - time.time()
        if remain < ARM_SETTLE_S:
            break
        if wait_armed_sticky(lambda: flight.ugv_armed, min(ARM_SETTLE_S + 0.5, remain)):
            run[armed_key] = True
            run[sent_key] = sent
            return True
        time.sleep(0.2)
    run[armed_key] = False
    run[sent_key] = sent
    log.error("ugv did not stay armed")
    return False


def arm_start(node: Any, flight: Flight, run: dict[str, Any]) -> None:
    """Wait until both FCUs are past calibration before FollowCar.

    Quad and rover arming are owned by the goal server (``/uav/rover_arm_command``
    for the car). The harness does not arm either vehicle.
    """
    del node  # retained for call-site compatibility
    run["ugv_ready"] = wait_flag(lambda: fcu_ready(flight.ugv), ARM_LIMIT_S)
    run["uav_ready"] = wait_flag(lambda: fcu_ready(flight.uav), ARM_LIMIT_S)


def wait_disarm(flight: Flight, limit_s: float) -> bool:
    """Wait until the quad arms, then until it disarms.

    When the mission is already idle and the quad is disarmed (land finished before
    this wait started), return True immediately.
    """
    if flight.done and flight.uav is not None and not flight.uav_armed:
        return True
    end = time.time() + limit_s
    while time.time() < end:
        if flight.uav_armed:
            break
        time.sleep(0.05)
    else:
        return False
    end = time.time() + limit_s
    while time.time() < end:
        if flight.uav is not None and not flight.uav_armed:
            return True
        time.sleep(0.05)
    return False


def stamp_s(stamp: Any) -> float:
    """Seconds from a ROS time stamp."""
    return stamp.sec + stamp.nanosec * 1e-9


class Link:
    """Clock, both vehicles, and a GUIDED arm/disarm through the companion's mavros."""

    def __init__(self, node: Any) -> None:
        """Subscribe to clock, both vehicle states, the quad pose, and timesync."""
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from mavros_msgs.msg import State, TimesyncStatus
        from rclpy.qos import qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock

        self.node = node
        self._rclpy = rclpy
        self.last: dict[str, Any] = {}
        self.count: dict[str, int] = {}
        node.create_subscription(Clock, "/clock", self._cb("clock"), 10)
        for vehicle in ("uav", "ugv"):
            node.create_subscription(
                State, f"/{vehicle}/mavros/state", self._cb(f"{vehicle}_state"), 10
            )
        node.create_subscription(
            PoseStamped,
            "/uav/mavros/local_position/pose",
            self._cb("uav_pose"),
            qos_profile_sensor_data,
        )
        node.create_subscription(
            TimesyncStatus,
            "/uav/mavros/timesync_status",
            self._cb("uav_timesync"),
            qos_profile_sensor_data,
        )

    def _cb(self, key: str) -> Callable[[Any], None]:
        def on_msg(msg: Any) -> None:
            self.last[key] = msg
            self.count[key] = self.count.get(key, 0) + 1

        return on_msg

    def _spin_until(self, pred: Callable[[], bool], timeout: float) -> bool:
        end = time.time() + timeout
        while time.time() < end:
            self._rclpy.spin_once(self.node, timeout_sec=0.1)
            if pred():
                return True
        return False

    def _call(self, srv_type: type, name: str, req: Any, timeout: float = 10) -> Any:
        cli = self.node.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        self._rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        return fut.result()

    def _connected(self, vehicle: str) -> bool:
        state = self.last.get(f"{vehicle}_state")
        return bool(state and state.connected)

    def streams(self, res: dict[str, Any]) -> None:
        """Clock, connections, message rates, and the pose-versus-clock comparison."""
        from mavros_msgs.srv import MessageInterval

        res["clock"] = self._spin_until(lambda: self.count.get("clock", 0) > 10, LINK_TIMEOUT_S)
        res["uav_connected"] = self._spin_until(lambda: self._connected("uav"), LINK_TIMEOUT_S)
        res["ugv_connected"] = self._spin_until(lambda: self._connected("ugv"), LINK_TIMEOUT_S)
        if res["uav_connected"]:
            res["uav_intervals_set"] = self._intervals(MessageInterval)
        res["uav_pose"] = self._spin_until(lambda: "uav_pose" in self.last, 60)
        res["uav_timesync"] = self._spin_until(lambda: "uav_timesync" in self.last, 30)
        self._timesync(res)
        self._pose_rate(res)

    def _intervals(self, message_interval: Any) -> list[bool]:
        return [
            bool(reply and reply.success)
            for reply in (
                self._call(
                    message_interval,
                    "/uav/mavros/set_message_interval",
                    message_interval.Request(message_id=msgid, message_rate=hz),
                )
                for msgid, hz in ((32, 50.0), (31, 50.0))
            )
        ]

    def _timesync(self, res: dict[str, Any]) -> None:
        if not res.get("uav_timesync"):
            return
        sample = self.last["uav_timesync"]
        res["uav_timesync_offset_ns"] = sample.estimated_offset_ns
        res["uav_timesync_rtt_ms"] = sample.round_trip_time_ms
        res["uav_timesync_remote_ns"] = sample.remote_timestamp_ns
        res["uav_timesync_header_s"] = stamp_s(sample.header.stamp)

    def _pose_rate(self, res: dict[str, Any]) -> None:
        if not (res.get("uav_pose") and res.get("clock")):
            return
        self.count["uav_pose"] = 0
        self._spin_until(lambda: self.count.get("uav_pose", 0) >= 50, 30)
        res["uav_pose_stamp_minus_clock_s"] = stamp_s(self.last["uav_pose"].header.stamp) - stamp_s(
            self.last["clock"].clock
        )
        n0, s0 = self.count["uav_pose"], stamp_s(self.last["clock"].clock)
        self._spin_until(lambda: stamp_s(self.last["clock"].clock) - s0 >= 5.0, 60)
        res["uav_pose_msgs_per_clock_s"] = (self.count["uav_pose"] - n0) / max(
            1e-9, stamp_s(self.last["clock"].clock) - s0
        )

    def arm(self, res: dict[str, Any]) -> None:
        """GUIDED, arm, and disarm through mavros."""
        from mavros_msgs.srv import CommandBool, SetMode

        if not res.get("uav_connected"):
            return
        reply = self._call(SetMode, "/uav/mavros/set_mode", SetMode.Request(custom_mode="GUIDED"))
        res["uav_guided_sent"] = bool(reply and reply.mode_sent)
        res["uav_guided"] = self._spin_until(lambda: self.last["uav_state"].mode == "GUIDED", 10)
        res["uav_armed"] = self._arm_until()
        if res["uav_armed"]:
            self._call(CommandBool, "/uav/mavros/cmd/arming", CommandBool.Request(value=False))
            res["uav_disarmed"] = self._spin_until(lambda: not self.last["uav_state"].armed, 10)

    def _arm_until(self) -> bool:
        from mavros_msgs.srv import CommandBool

        end = time.time() + 180
        while time.time() < end:
            reply = self._call(
                CommandBool, "/uav/mavros/cmd/arming", CommandBool.Request(value=True)
            )
            if bool(reply and reply.success) and self._spin_until(
                lambda: self.last["uav_state"].armed, 5
            ):
                return True
            self._spin_until(lambda: False, 3)
        return False


def link(out: Path) -> None:
    """Clock and both vehicles on the companion's mavros graph, then GUIDED, arm, disarm."""
    import rclpy

    rclpy.init()
    node = rclpy.create_node("sim_test")
    check = Link(node)
    res: dict[str, Any] = {}
    t0 = time.time()
    check.streams(res)
    check.arm(res)
    state = check.last.get("ugv_state")
    res["ugv_mode"] = state.mode if state is not None else None
    res["wall_s"] = round(time.time() - t0, 1)
    write_json(str(out), res)
    log.info(json.dumps(res))
    node.destroy_node()
    rclpy.shutdown()
