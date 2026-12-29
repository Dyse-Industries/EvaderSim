"""MAVROS clients: connection, mode, arming, battery, and the quad's pose and setpoints.

One client per vehicle namespace (``/uav/mavros`` or ``/ugv/mavros``). The quad
subclass adds the local pose and takeoff/land commands. Arm and disarm fail
immediately when that vehicle's MAVROS link is down, so a missing rover radio
does not block the caller. ``BatteryMonitor`` holds one vehicle's latest battery
percentage, and ``DelayedDisarm`` disarms one vehicle after a delay.
"""

from __future__ import annotations

import contextlib
import math
import os
import threading
import time
from collections.abc import Callable, Sequence
from typing import Any

import rclpy
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import (
    ExtendedState,
    ManualControl,
    PositionTarget,
    State,
    Waypoint,
    WaypointReached,
)
from mavros_msgs.srv import (
    CommandBool,
    CommandTOL,
    MessageInterval,
    SetMode,
    WaypointClear,
    WaypointPush,
    WaypointSetCurrent,
)
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState

from evader_ros.msg_io import Ros2PosePub

LOCAL_POSITION_NED = 32
GLOBAL_POSITION_INT = 33
ATTITUDE_QUATERNION = 31
SERVO_OUTPUT_RAW = 36
POSITION_TARGET_GLOBAL_INT = 87
EXTENDED_SYS_STATE = 245
FOLLOW_TARGET_SYSID = 2
FOLLOW_TARGET_COMPID = 191
ARDUCOPTER_MODE_FOLLOW = 23
_FOLLOW_CMODE = f"CMODE({ARDUCOPTER_MODE_FOLLOW})"
_MAV_CMD_DO_SET_MODE = 176
_MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MAVLINK_ROUTER_ENDPOINT = "udpin:127.0.0.1:14542"
_EXTENDED_STATE_RATE_HZ = 2.0
_UAV_SYSID = 1
_EARTH_RADIUS_M = 6378137.0


def enu_to_wgs84(
    x_e: float,
    y_n: float,
    z_u: float,
    origin_lat_deg: float,
    origin_lon_deg: float,
    origin_alt_m: float,
) -> tuple[float, float, float]:
    """Convert local ENU meters relative to an EKF origin into WGS84 ``(lat, lon, alt_amsl)``."""
    lat = float(origin_lat_deg) + math.degrees(float(y_n) / _EARTH_RADIUS_M)
    cos_lat = math.cos(math.radians(float(origin_lat_deg)))
    lon = float(origin_lon_deg) + math.degrees(
        float(x_e) / (_EARTH_RADIUS_M * max(abs(cos_lat), 1e-6))
    )
    alt = float(origin_alt_m) + float(z_u)
    return lat, lon, alt


def wgs84_to_en(
    lat_deg: float, lon_deg: float, origin_lat_deg: float, origin_lon_deg: float
) -> tuple[float, float]:
    """Convert WGS84 into ``(x_e, y_n)`` meters from an EKF origin. Inverse of :func:`enu_to_wgs84`."""
    cos_lat = math.cos(math.radians(origin_lat_deg))
    x_e = math.radians(lon_deg - origin_lon_deg) * _EARTH_RADIUS_M * max(abs(cos_lat), 1e-6)
    return x_e, math.radians(lat_deg - origin_lat_deg) * _EARTH_RADIUS_M


class _MavlinkRouterFollowLink:
    """``pymavlink`` client on ``mavlink-routerd``: reads UAV ``GLOBAL_POSITION_INT``, sends ``FOLLOW_TARGET``."""

    def __init__(
        self,
        endpoint: str = MAVLINK_ROUTER_ENDPOINT,
        *,
        now_s: Callable[[], float] = time.monotonic,
    ) -> None:
        self._endpoint = endpoint
        self._now_s = now_s
        self._lock = threading.Lock()
        self._conn: Any = None
        self._global_fix: tuple[float, float, float, float] | None = None
        self._last_mode_cmd_s = -1.0
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def send_follow_mode(self) -> bool:
        """Command ArduCopter mode 23 (FOLLOW) via MAV_CMD_DO_SET_MODE, throttled to 0.5 s."""
        now = self._now_s()
        with self._lock:
            conn = self._conn
            if conn is None or now - self._last_mode_cmd_s < 0.5:
                return False
            self._last_mode_cmd_s = now
        try:
            conn.mav.command_long_send(
                _UAV_SYSID,
                1,
                _MAV_CMD_DO_SET_MODE,
                0,
                _MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                ARDUCOPTER_MODE_FOLLOW,
                0,
                0,
                0,
                0,
                0,
            )
            return True
        except OSError:
            self._drop(conn)
            return False

    def global_fix(self) -> tuple[float, float, float, float] | None:
        """Latest UAV ``(lat_deg, lon_deg, alt_amsl_m, home_alt_amsl_m)``, or None."""
        with self._lock:
            return self._global_fix

    def send_follow_target(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_amsl_m: float,
        vx_n: float = 0.0,
        vy_e: float = 0.0,
        vz_d: float = 0.0,
    ) -> bool:
        """Send one ``FOLLOW_TARGET`` (msg 144) stamped with Vehicle B's sysid."""
        with self._lock:
            conn = self._conn
        if conn is None:
            return False
        ts_ms = int(self._now_s() * 1000.0) & 0xFFFFFFFFFFFFFFFF
        try:
            conn.mav.follow_target_send(
                ts_ms,
                0x03,  # est_capabilities: position + velocity
                round(lat_deg * 1e7),
                round(lon_deg * 1e7),
                float(alt_amsl_m),
                [float(vx_n), float(vy_e), float(vz_d)],
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                0,
            )
            return True
        except OSError:
            self._drop(conn)
            return False

    def _drop(self, conn: Any) -> None:
        with self._lock:
            if self._conn is conn:
                self._conn = None
        with contextlib.suppress(Exception):
            conn.close()

    def _read_loop(self) -> None:
        os.environ.setdefault("MAVLINK20", "1")
        from pymavlink import mavutil

        while True:
            try:
                conn = mavutil.mavlink_connection(
                    self._endpoint,
                    source_system=FOLLOW_TARGET_SYSID,
                    source_component=FOLLOW_TARGET_COMPID,
                )
            except OSError:
                time.sleep(1.0)
                continue
            with self._lock:
                self._conn = conn
            try:
                while True:
                    msg = conn.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2.0)
                    if msg is None:
                        continue
                    if msg.get_srcSystem() != _UAV_SYSID:
                        continue
                    if msg.lat == 0 and msg.lon == 0:
                        continue
                    alt_amsl = msg.alt * 1e-3
                    home_amsl = (msg.alt - msg.relative_alt) * 1e-3
                    with self._lock:
                        self._global_fix = (msg.lat * 1e-7, msg.lon * 1e-7, alt_amsl, home_amsl)
            except OSError:
                pass
            finally:
                self._drop(conn)


def battery_is_low(percentage: float, fraction: float) -> bool:
    """True when a finite, non-negative percentage is under the limit.

    A missing or negative percentage is unknown, not low.
    """
    return math.isfinite(percentage) and percentage >= 0.0 and percentage < fraction


def call_service(cli: Any, request: Any, timeout_s: float = 5.0) -> Any:
    """One service call. A timeout drops the pending request and returns None."""
    if not cli.wait_for_service(timeout_sec=min(timeout_s, 2.0)):
        return None
    try:
        return cli.call(request, timeout_sec=timeout_s)
    except Exception:
        return None


class BatteryMonitor:
    """Latest percentage on one MAVROS ``battery`` topic."""

    def __init__(self, node: Node, namespace: str, *, callback_group: object | None = None) -> None:
        """Subscribe to ``<namespace>/battery``."""
        self._percentage: float | None = None
        node.create_subscription(
            BatteryState,
            f"{namespace}/battery",
            self._on_battery,
            qos_profile_sensor_data,
            callback_group=callback_group,
        )

    def percentage(self) -> float | None:
        """The last reported percentage, or None before the first message."""
        return self._percentage

    def _on_battery(self, msg: BatteryState) -> None:
        self._percentage = float(msg.percentage)


class VehicleMavrosClient:
    """State, mode, arming, and battery for one MAVROS namespace."""

    def __init__(
        self,
        node: Node,
        namespace: str,
        arm_timeout_s: float,
        mode_timeout_s: float,
        *,
        callback_group: object | None = None,
    ) -> None:
        """Subscribe to state and battery and create the arm and mode clients."""
        self.node = node
        self.namespace = namespace
        self.arm_timeout_s = float(arm_timeout_s)
        self.mode_timeout_s = float(mode_timeout_s)
        self._lock = threading.Lock()
        self._connected: bool | None = None
        self._armed = False
        self._mode = ""
        self._inflight: dict[object, Any] = {}
        self._arm_cli = node.create_client(
            CommandBool, f"{namespace}/cmd/arming", callback_group=callback_group
        )
        self._mode_cli = node.create_client(
            SetMode, f"{namespace}/set_mode", callback_group=callback_group
        )
        node.create_subscription(
            State, f"{namespace}/state", self._on_state, 10, callback_group=callback_group
        )
        self.battery = BatteryMonitor(node, namespace, callback_group=callback_group)

    def is_connected(self) -> bool:
        """True after a state message with ``connected`` set."""
        with self._lock:
            return bool(self._connected)

    def is_armed(self) -> bool:
        """Latest armed flag. False until the first state message."""
        with self._lock:
            return self._armed

    def mode(self) -> str:
        """Latest custom mode string. Empty until the first state message."""
        with self._lock:
            return self._mode

    def command_mode(self, target_mode: str) -> None:
        """Send one mode request and return. No-op when the link is down or one is in flight."""
        if not self.is_connected():
            return
        self._submit(self._mode_cli, SetMode.Request(custom_mode=target_mode))

    def command_arm(self, value: bool) -> None:
        """Send one arming request and return. No-op when the link is down or one is in flight."""
        if not self.is_connected():
            return
        self._submit(self._arm_cli, CommandBool.Request(value=value))

    def set_mode(self, target_mode: str) -> bool:
        """Command a mode and confirm it on ``state``. False when the link is down."""
        return self._retry(
            lambda: self.mode() == target_mode,
            lambda: call_service(self._mode_cli, SetMode.Request(custom_mode=target_mode)),
            self.mode_timeout_s,
            f"set_mode {target_mode}",
        )

    def arm(self) -> bool:
        """Arm and confirm ``state.armed``. False when the link is down."""
        return self._set_armed(True)

    def disarm(self) -> bool:
        """Disarm and confirm it. False when the link is down."""
        return self._set_armed(False)

    def _set_armed(self, value: bool) -> bool:
        action = "arm" if value else "disarm"
        gap = 2.0 if value else 0.5
        return self._retry(
            lambda: self.is_armed() == value,
            lambda: call_service(self._arm_cli, CommandBool.Request(value=value)),
            self.arm_timeout_s,
            action,
            gap_s=gap,
        )

    def _on_state(self, msg: State) -> None:
        connected = bool(msg.connected)
        with self._lock:
            prev = self._connected
            self._connected = connected
            self._armed = bool(msg.armed)
            self._mode = str(msg.mode)
        if prev is None or connected != prev:
            word = "connected" if connected else "disconnected"
            self.node.get_logger().info(f"{self.namespace} {word}")

    def _refuse_if_down(self, action: str) -> bool:
        """True when ``action`` must stop because this vehicle's link is down."""
        if self.is_connected():
            return False
        self.node.get_logger().warning(f"{self.namespace} disconnected; {action} refused")
        return True

    def _retry(
        self,
        done: Callable[[], bool],
        attempt: Callable[[], object],
        timeout_s: float,
        action: str,
        gap_s: float = 0.5,
    ) -> bool:
        """Repeat ``attempt`` until ``done`` or the node-clock deadline. The wait sleeps."""
        deadline = self._now() + timeout_s
        next_call = 0.0
        while rclpy.ok() and self._now() < deadline:
            if self._refuse_if_down(action):
                return False
            if done():
                return True
            if self._now() >= next_call:
                attempt()
                next_call = self._now() + gap_s
            self._sleep(0.2)
        return bool(done())

    def _wait(self, pred: Callable[[], bool], timeout_s: float) -> bool:
        deadline = self._now() + timeout_s
        while rclpy.ok() and self._now() < deadline:
            if pred():
                return True
            self._sleep(0.1)
        return bool(pred())

    def _now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _sleep(self, seconds: float) -> None:
        """Block on the node clock. The thread is descheduled for the wait."""
        self.node.get_clock().sleep_for(Duration(seconds=max(0.0, seconds)))

    def _submit(self, cli: object, request: object) -> None:
        """Start one service call and return while it is in flight.

        The goal loop confirms mode and arming on the state subscription.
        """
        with self._lock:
            pending = self._inflight.get(cli)
            if pending is not None and not pending.done():
                return
        if not cli.service_is_ready():
            return
        future = cli.call_async(request)
        with self._lock:
            self._inflight[cli] = future


class UgvMavrosClient(VehicleMavrosClient):
    """Rover client: arming, MANUAL ``manual_control``, GUIDED pose, AUTO mission, origin, and rates."""

    _MANUAL_RELEASE = 32767.0
    _FRAME_MISSION = 2
    _FRAME_GLOBAL_RELATIVE_ALT = 3
    _CMD_NAV_WAYPOINT = 16
    _CMD_DO_CHANGE_SPEED = 178

    def __init__(
        self,
        node: Node,
        namespace: str,
        arm_timeout_s: float,
        mode_timeout_s: float,
        *,
        rc_out_rate_hz: float = 20.0,
        local_pose_rate_hz: float = 20.0,
        uav_origin_topic: str = "/uav/mavros/global_position/gp_origin",
        callback_group: object | None = None,
    ) -> None:
        """Add manual-control, guided setpoint, mission, EKF origin, and stream rate interfaces."""
        super().__init__(
            node,
            namespace,
            arm_timeout_s,
            mode_timeout_s,
            callback_group=callback_group,
        )
        self._rates_set = False
        self._rates_inflight = False
        self._rc_out_rate_hz = float(rc_out_rate_hz)
        self._local_pose_rate_hz = float(local_pose_rate_hz)
        self._uav_origin: tuple[float, float, float] | None = None
        self._ugv_origin: tuple[float, float, float] | None = None
        self._mission_reached_seq: int | None = None
        self._interval_cli = node.create_client(
            MessageInterval, f"{namespace}/set_message_interval", callback_group=callback_group
        )
        self._manual_pub = node.create_publisher(
            ManualControl, f"{namespace}/manual_control/send", 10
        )
        self._pose_pub = Ros2PosePub(node, f"{namespace}/setpoint_position/local")
        self._set_origin_pub = node.create_publisher(
            GeoPointStamped, f"{namespace}/global_position/set_gp_origin", 10
        )
        self._mission_push_cli = node.create_client(
            WaypointPush, f"{namespace}/mission/push", callback_group=callback_group
        )
        self._mission_clear_cli = node.create_client(
            WaypointClear, f"{namespace}/mission/clear", callback_group=callback_group
        )
        self._mission_set_current_cli = node.create_client(
            WaypointSetCurrent, f"{namespace}/mission/set_current", callback_group=callback_group
        )
        node.create_subscription(
            WaypointReached,
            f"{namespace}/mission/reached",
            self._on_mission_reached,
            10,
            callback_group=callback_group,
        )
        node.create_subscription(
            GeoPointStamped,
            uav_origin_topic,
            self._on_uav_origin,
            10,
            callback_group=callback_group,
        )
        node.create_subscription(
            GeoPointStamped,
            f"{namespace}/global_position/gp_origin",
            self._on_ugv_origin,
            10,
            callback_group=callback_group,
        )

    def ekf_origin(self) -> tuple[float, float, float] | None:
        """Active ``(lat_deg, lon_deg, alt_amsl_m)`` EKF origin, preferring the UGV's confirmed one."""
        with self._lock:
            return self._ugv_origin if self._ugv_origin is not None else self._uav_origin

    def _publish_origin_if_needed(self) -> None:
        with self._lock:
            if not self._connected or self._ugv_origin is not None or self._uav_origin is None:
                return
            lat, lon, alt = self._uav_origin
        msg = GeoPointStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.position.latitude = lat
        msg.position.longitude = lon
        msg.position.altitude = alt
        self._set_origin_pub.publish(msg)

    def _on_uav_origin(self, msg: GeoPointStamped) -> None:
        origin = (
            float(msg.position.latitude),
            float(msg.position.longitude),
            float(msg.position.altitude),
        )
        if not all(math.isfinite(v) for v in origin):
            return
        with self._lock:
            self._uav_origin = origin
        self._publish_origin_if_needed()

    def _on_ugv_origin(self, msg: GeoPointStamped) -> None:
        origin = (
            float(msg.position.latitude),
            float(msg.position.longitude),
            float(msg.position.altitude),
        )
        if not all(math.isfinite(v) for v in origin):
            return
        with self._lock:
            prev = self._ugv_origin
            self._ugv_origin = origin
        if prev is None:
            self.node.get_logger().info(
                f"{self.namespace} EKF origin confirmed ({origin[0]:.6f}, {origin[1]:.6f})"
            )

    def request_rc_out_rate(self, hz: float) -> bool:
        """Ask MAVROS for ``SERVO_OUTPUT_RAW`` and local pose/attitude streams on connect."""
        with self._lock:
            if self._rates_set:
                return True
            if self._rates_inflight:
                return False
            self._rates_inflight = True
        try:
            streams = (
                (SERVO_OUTPUT_RAW, float(hz)),
                (LOCAL_POSITION_NED, self._local_pose_rate_hz),
                (ATTITUDE_QUATERNION, self._local_pose_rate_hz),
            )
            ok = True
            for message_id, rate in streams:
                resp = call_service(
                    self._interval_cli,
                    MessageInterval.Request(message_id=message_id, message_rate=rate),
                )
                ok = ok and bool(resp and resp.success)
            if not ok:
                return False
            with self._lock:
                if not self._connected:
                    return False
                self._rates_set = True
            self.node.get_logger().info(
                f"{self.namespace} streams set (rc/out {float(hz):g} Hz, "
                f"local_pose {self._local_pose_rate_hz:g} Hz)"
            )
            return True
        finally:
            with self._lock:
                self._rates_inflight = False

    def _on_state(self, msg: State) -> None:
        super()._on_state(msg)
        if not msg.connected:
            with self._lock:
                self._rates_set = False
            return
        self._publish_origin_if_needed()
        if self._rates_set or self._rates_inflight or not self._interval_cli.service_is_ready():
            return
        self.request_rc_out_rate(self._rc_out_rate_hz)

    def send_manual_control(self, steer: float, throttle: float) -> None:
        """Send normalized rover steer (+left) and throttle (+forward) via ``MANUAL_CONTROL``.

        Under ArduRover default ``PILOT_STEER_TYPE 0``, the reverse-steer flip
        in ``Mode::get_pilot_desired_steering_and_throttle`` cancels the flip in
        ``AP_MotorsUGV::output_regular``, so ``y = -1000 * steer`` maps directly
        to physical wheel steer across forward, slew, and reverse.
        """
        if not (math.isfinite(steer) and math.isfinite(throttle)):
            raise ValueError(f"rover command is not finite: steer={steer}, throttle={throttle}")

        throttle_cmd = max(-1.0, min(1.0, float(throttle)))
        steer_cmd = max(-1.0, min(1.0, -float(steer)))
        msg = ManualControl()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.x = 0.0
        msg.y = float(round(1000.0 * steer_cmd))
        msg.z = float(round(1000.0 * throttle_cmd))
        msg.r = 0.0
        msg.buttons = 0
        self._manual_pub.publish(msg)

    def release_manual_control(self) -> None:
        """Clear MAVLink ``MANUAL_CONTROL`` overrides (INT16_MAX) so RC/neutral takes over."""
        msg = ManualControl()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.x = self._MANUAL_RELEASE
        msg.y = self._MANUAL_RELEASE
        msg.z = self._MANUAL_RELEASE
        msg.r = self._MANUAL_RELEASE
        msg.buttons = 0
        self._manual_pub.publish(msg)

    def send_pose(self, target: PoseStamped) -> None:
        """Publish one local ENU pose setpoint on ``setpoint_position/local`` for GUIDED mode."""
        self._pose_pub.publish(
            self.node.get_clock().now().to_msg(),
            target.pose,
            frame_id=target.header.frame_id or "map",
        )

    def push_enu_mission(
        self,
        xs: Sequence[float],
        ys: Sequence[float],
        vs: Sequence[float] = (),
    ) -> int | None:
        """Clear, upload WGS84 waypoints (with ``DO_CHANGE_SPEED``), and reset mission cursor.

        Returns the sequence index of the final ``NAV_WAYPOINT`` item, or None on failure.
        """
        if self._refuse_if_down("mission push"):
            return None
        origin = self.ekf_origin()
        if origin is None:
            self.node.get_logger().warning(
                f"{self.namespace} EKF origin unknown; cannot convert ENU mission to WGS84"
            )
            return None
        self.clear_mission()
        waypoints: list[Waypoint] = []
        last_speed: float | None = None
        last_nav_seq: int | None = None
        for idx, (x, y) in enumerate(zip(xs, ys, strict=True)):
            if idx < len(vs):
                spd = float(vs[idx])
                if math.isfinite(spd) and spd > 0.0 and spd != last_speed:
                    spd_wp = Waypoint()
                    spd_wp.frame = self._FRAME_MISSION
                    spd_wp.command = self._CMD_DO_CHANGE_SPEED
                    spd_wp.is_current = len(waypoints) == 0
                    spd_wp.autocontinue = True
                    spd_wp.param1 = 1.0  # ground speed
                    spd_wp.param2 = spd
                    spd_wp.param3 = -1.0  # no throttle change
                    waypoints.append(spd_wp)
                    last_speed = spd
            lat, lon, _ = enu_to_wgs84(float(x), float(y), 0.0, *origin)
            wp = Waypoint()
            wp.frame = self._FRAME_GLOBAL_RELATIVE_ALT
            wp.command = self._CMD_NAV_WAYPOINT
            wp.is_current = len(waypoints) == 0
            wp.autocontinue = True
            wp.x_lat = lat
            wp.y_long = lon
            wp.z_alt = 0.0
            last_nav_seq = len(waypoints)
            waypoints.append(wp)
        with self._lock:
            self._mission_reached_seq = None
        resp = call_service(
            self._mission_push_cli,
            WaypointPush.Request(start_index=0, waypoints=waypoints),
        )
        if not (resp and resp.success):
            return None
        call_service(self._mission_set_current_cli, WaypointSetCurrent.Request(wp_seq=0))
        return last_nav_seq

    def clear_mission(self) -> bool:
        """Clear the onboard mission via ``mission/clear``."""
        if not self.is_connected():
            return False
        resp = call_service(self._mission_clear_cli, WaypointClear.Request())
        return bool(resp and resp.success)

    def mission_reached_seq(self) -> int | None:
        """Latest reached mission waypoint sequence index, or None."""
        with self._lock:
            return self._mission_reached_seq

    def _on_mission_reached(self, msg: WaypointReached) -> None:
        with self._lock:
            self._mission_reached_seq = int(msg.wp_seq)


class UavMavrosClient(VehicleMavrosClient):
    """Quad client: local pose, message rates, takeoff, and land.

    Local position and attitude are requested when the MAVROS link connects.
    """

    def __init__(
        self,
        node: Node,
        namespace: str,
        arm_timeout_s: float,
        mode_timeout_s: float,
        *,
        pose_rate_hz: float,
        callback_group: object | None = None,
    ) -> None:
        """Add the local-position subscription and the takeoff and rate clients."""
        super().__init__(
            node,
            namespace,
            arm_timeout_s,
            mode_timeout_s,
            callback_group=callback_group,
        )
        self._pose: PoseStamped | None = None
        self._velocity: TwistStamped | None = None
        self._follow_link = _MavlinkRouterFollowLink(now_s=self._now)
        self._rates_set = False
        self._rates_inflight = False
        self._pose_rate_hz = float(pose_rate_hz)
        self._tol_cli = node.create_client(
            CommandTOL, f"{namespace}/cmd/takeoff", callback_group=callback_group
        )
        self._interval_cli = node.create_client(
            MessageInterval, f"{namespace}/set_message_interval", callback_group=callback_group
        )
        self._pose_pub = Ros2PosePub(node, f"{namespace}/setpoint_position/local")
        self._raw_pub = node.create_publisher(PositionTarget, f"{namespace}/setpoint_raw/local", 10)
        node.create_subscription(
            PoseStamped,
            f"{namespace}/local_position/pose",
            self._on_pose,
            qos_profile_sensor_data,
            callback_group=callback_group,
        )
        self._landed_state: int | None = None
        node.create_subscription(
            ExtendedState,
            f"{namespace}/extended_state",
            self._on_extended,
            10,
            callback_group=callback_group,
        )

    def pose(self) -> PoseStamped | None:
        """Latest local pose, or None before the first sample."""
        with self._lock:
            return self._pose

    def velocity(self) -> TwistStamped | None:
        """Latest local velocity, or None before the first sample."""
        with self._lock:
            return self._velocity

    def is_guided_armed(self) -> bool:
        """Armed in GUIDED."""
        with self._lock:
            return self._armed and self._mode == "GUIDED"

    def is_autonomous_armed(self) -> bool:
        """Armed in GUIDED or FOLLOW."""
        with self._lock:
            return self._armed and self._mode in ("GUIDED", "FOLLOW")

    def pose_ready(self) -> bool:
        """True once a local pose has arrived."""
        return self.pose() is not None

    def wait_connected(self, timeout_s: float) -> bool:
        """Block until MAVROS reports the FCU link, or the timeout."""
        return self._wait(self.is_connected, timeout_s)

    def wait_pose_ready(self, timeout_s: float) -> bool:
        """Block until a local pose arrives, or the timeout."""
        return self._wait(self.pose_ready, timeout_s)

    def request_pose_rates(self, hz: float) -> bool:
        """Ask MAVROS for local position, attitude and the tracked target at ``hz``.

        Accepted once per connection. A later connect asks again.
        """
        with self._lock:
            if self._rates_set:
                return True
            if self._rates_inflight:
                return False
            self._rates_inflight = True
        try:
            ok = True
            streams = (
                (LOCAL_POSITION_NED, float(hz)),
                (GLOBAL_POSITION_INT, float(hz)),
                (ATTITUDE_QUATERNION, float(hz)),
                # The target ArduCopter is tracking, FOLLOW included: setpoint_raw/target_global.
                (POSITION_TARGET_GLOBAL_INT, float(hz)),
                (EXTENDED_SYS_STATE, min(float(hz), _EXTENDED_STATE_RATE_HZ)),
            )
            for message_id, rate in streams:
                resp = call_service(
                    self._interval_cli,
                    MessageInterval.Request(message_id=message_id, message_rate=rate),
                )
                ok = ok and bool(resp and resp.success)
            if not ok:
                return False
            with self._lock:
                if not self._connected:
                    return False
                self._rates_set = True
            self.node.get_logger().info(
                f"{self.namespace} local position stream at {float(hz):g} Hz"
            )
            return True
        finally:
            with self._lock:
                self._rates_inflight = False

    def command_mode(self, target_mode: str) -> None:
        """Request ``target_mode``. FOLLOW (mode 23) is sent directly since MAVROS omits it."""
        if target_mode == "FOLLOW":
            self._follow_link.send_follow_mode()
            return
        super().command_mode(target_mode)

    def _on_state(self, msg: State) -> None:
        super()._on_state(msg)
        if msg.mode == _FOLLOW_CMODE:
            with self._lock:
                self._mode = "FOLLOW"
        if not msg.connected:
            with self._lock:
                self._rates_set = False
            return
        # The interval service appears after mavros. Skip until it does so this
        # callback does not block the state subscription on the wait.
        if self._rates_set or self._rates_inflight or not self._interval_cli.service_is_ready():
            return
        self.request_pose_rates(self._pose_rate_hz)

    def takeoff(self, height_m: float) -> bool:
        """Send a takeoff command. False when the link is down or the command is rejected."""
        if self._refuse_if_down("takeoff"):
            return False
        resp = call_service(self._tol_cli, CommandTOL.Request(altitude=float(height_m)))
        return bool(resp and resp.success)

    def land(self) -> bool:
        """Command LAND and confirm the mode. False when the link is down."""
        return self.set_mode("LAND")

    def send_pose(self, target: PoseStamped) -> None:
        """Stamp and publish one local pose setpoint. An empty frame is ``map``."""
        self._pose_pub.publish(
            self.node.get_clock().now().to_msg(),
            target.pose,
            frame_id=target.header.frame_id or "map",
        )

    def send_vel_alt(self, vx: float, vy: float, z_m: float, yaw_rate: float = 0.0) -> None:
        """Publish one ENU horizontal-velocity + altitude + yaw-rate setpoint on ``setpoint_raw/local``."""
        msg = PositionTarget()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        msg.type_mask = (
            PositionTarget.IGNORE_PX
            | PositionTarget.IGNORE_PY
            | PositionTarget.IGNORE_VZ
            | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.IGNORE_YAW
        )
        msg.position.z = float(z_m)
        msg.velocity.x = float(vx)
        msg.velocity.y = float(vy)
        msg.yaw_rate = float(yaw_rate)
        self._raw_pub.publish(msg)

    def send_follow_target(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_m: float,
        vx_n: float = 0.0,
        vy_e: float = 0.0,
        vz_d: float = 0.0,
    ) -> None:
        """Send one MAVLink ``FOLLOW_TARGET`` (msg 144) frame through ``mavlink-routerd``."""
        self._follow_link.send_follow_target(
            lat_deg, lon_deg, alt_m, vx_n=vx_n, vy_e=vy_e, vz_d=vz_d
        )

    def local_enu_to_global(
        self, x_e: float, y_n: float, z_u: float
    ) -> tuple[float, float, float] | None:
        """Convert local ENU to WGS84 ``(lat, lon, alt_amsl)`` using UAV ``GLOBAL_POSITION_INT``."""
        with self._lock:
            pose = self._pose
        fix = self._follow_link.global_fix()
        if pose is None or fix is None:
            return None
        uav_lat, uav_lon, _uav_alt_amsl, home_amsl = fix
        de = float(x_e) - float(pose.pose.position.x)
        dn = float(y_n) - float(pose.pose.position.y)
        lat = uav_lat + math.degrees(dn / _EARTH_RADIUS_M)
        cos_lat = math.cos(math.radians(uav_lat))
        lon = uav_lon + math.degrees(de / (_EARTH_RADIUS_M * max(abs(cos_lat), 1e-6)))
        alt_amsl = home_amsl + float(z_u)
        return lat, lon, alt_amsl

    def _on_pose(self, msg: PoseStamped) -> None:
        with self._lock:
            self._pose = msg

    def _on_velocity(self, msg: TwistStamped) -> None:
        with self._lock:
            self._velocity = msg

    def in_air(self) -> bool:
        """Copter reports IN_AIR: its own takeoff has finished, or it is flying."""
        with self._lock:
            return self._landed_state == ExtendedState.LANDED_STATE_IN_AIR

    def _on_extended(self, msg: ExtendedState) -> None:
        with self._lock:
            self._landed_state = int(msg.landed_state)


class DelayedDisarm:
    """Disarm one vehicle after a delay unless cancelled first or ``blocked`` at expiry."""

    def __init__(
        self,
        node: Node,
        client: VehicleMavrosClient,
        delay_s: Callable[[], float],
        blocked: Callable[[], bool],
        *,
        callback_group: object | None = None,
    ) -> None:
        """Hold the client. ``delay_s`` is read each time a disarm is scheduled."""
        self._node = node
        self._client = client
        self._delay_s = delay_s
        self._blocked = blocked
        self._cb = callback_group
        self._timer: Any = None
        self._gen = 0

    def pending(self) -> bool:
        """True while a disarm is scheduled."""
        return self._timer is not None

    def cancel(self) -> None:
        """Drop the pending disarm, including a timer already firing."""
        self._gen += 1
        self._stop_timer()

    def schedule(self) -> None:
        """Start the delay again."""
        self.cancel()
        gen = self._gen
        delay = float(self._delay_s())
        # A zero period spins the executor and can fire before the goal slot is released.
        period = delay if delay > 0.0 else 0.05
        self._timer = self._node.create_timer(
            period, lambda: self._fire(gen), callback_group=self._cb
        )

    def _fire(self, gen: int) -> None:
        self._stop_timer()
        if gen != self._gen or self._blocked():
            return
        if not self._client.disarm():
            self._node.get_logger().warning(f"{self._client.namespace} disarm did not complete")

    def _stop_timer(self) -> None:
        timer, self._timer = self._timer, None
        if timer is not None:
            timer.cancel()
