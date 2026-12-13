"""Operator console: browser controller in, car radio out.

The page controls the car. Every 20 ms the console sends that car's pulse widths
through the quad-mounted RC radio (UDP to SITL in sim). While the car session is
held, those are the operator's sticks. Otherwise the frame is ``/ugv/drive_ff``
while a drive is active, and neutral otherwise.

Follow, hover, and cancel are actions on the quad goal server. The console does
not open a MAVLink or MAVROS client. Quad stick control waits on an interface
from that server.

Losing the car controller is a simulator error when Gazebo controls are enabled:
the console pauses the world and tells every open page. In the field the pause
path is a no-op.

    ros2 run evader_operator operator_bridge
"""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import mimetypes
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from . import operator_logger as log
from .browser_websocket import ConnectionClosed, WebSocket, handshake_response
from .car_radio import CarRcRadio, UdpCarRcRadio, make_car_radio, select_car_pwm
from .channel_map import ChannelMap, VehicleInput
from .gz_client import WorldControl
from .mjpeg_camera_feeds import DRIVER_CAMERAS, RAW_CAMERAS, Cameras

SEND_PERIOD = 0.02
STATUS_PERIOD = 0.1
TRACK_NAMES = {0: "ACQUIRING", 1: "LOCKED", 2: "COASTING", 3: "LOST"}
LOG_LIMIT = 400
_LOG_LEVELS = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}
CAMERA_MAX_FPS = 20
PAGE_DIR = Path(__file__).parent / "page"
_DESCRIPTION = "Operator console: browser controller in, car radio out."


@dataclass
class ControllerSession:
    """One channel map, its sticks, the browser socket, and the car radio."""

    map: ChannelMap
    input: VehicleInput
    client: WebSocket | None = None
    source: str = "gamepad"
    last_input: float = 0.0
    started: bool = False
    released: bool = False
    error: str | None = None
    sent: int = 0
    radio: CarRcRadio | None = None


class OperatorConsole:
    """Pages in, car radio out, and a paused world when the car controller drops."""

    def __init__(
        self,
        maps: list[ChannelMap],
        world: WorldControl,
        timeout: float,
        *,
        cameras: Cameras | None = None,
        car_radio: CarRcRadio | None = None,
        mission: Any | None = None,
    ) -> None:
        """Build one session per map and attach the car radio when given."""
        self.vehicles = {m.vehicle: ControllerSession(m, VehicleInput(m)) for m in maps}
        self.world = world
        self.timeout = timeout
        self.pages: set[WebSocket] = set()
        self.cameras = cameras
        self.mission = mission
        self.health: dict[str, Any] = {"level": "ok", "checks": []}
        self.track: str | None = None
        self.phase: str | None = None
        self._logs: deque[dict[str, str]] = deque(maxlen=LOG_LIMIT)
        self._log_lock = threading.Lock()
        self._drive_lock = threading.Lock()
        self._drive_active = False
        self._drive_steer = 0.0
        self._drive_throttle = 0.0
        self._uav_latch_pub: Any | None = None
        self._ugv_latch_pub: Any | None = None
        self._latch_sent: dict[str, bool | None] = {"uav": None, "ugv": None}
        if car_radio is not None and "car" in self.vehicles:
            self.vehicles["car"].radio = car_radio
        else:
            for session in self.vehicles.values():
                if session.map.vehicle == "car" and session.radio is None:
                    session.radio = UdpCarRcRadio("127.0.0.1", session.map.sitl_rc_port)

    def set_health(self, snapshot: dict[str, Any] | None) -> None:
        """Replace the latched companion health snapshot from ``/companion/health``."""
        if not snapshot or not isinstance(snapshot, dict):
            return
        level = str(snapshot.get("level") or "ok")
        checks = snapshot.get("checks") if isinstance(snapshot.get("checks"), list) else []
        self.health = {"level": level, "checks": checks}

    def set_track(self, state: int | str | None) -> None:
        """Latch ``/ugv/track_status`` as an ACQUIRING/LOCKED/COASTING/LOST label."""
        if state is None:
            return
        if isinstance(state, str):
            label = state.strip().upper()
            if label in TRACK_NAMES.values():
                self.track = label
            return
        self.track = TRACK_NAMES.get(int(state))

    def add_ros_log(self, sec: int, nanosec: int, level: int, name: str, msg: str) -> None:
        """Keep one ``/rosout`` line. The page reads the buffer only while the console is open."""
        node = name.rsplit("/", 1)[-1] if name else name
        tenth = nanosec // 100_000_000
        clock = f"{sec // 3600 % 24:02d}:{sec % 3600 // 60:02d}:{sec % 60:02d}.{tenth}"
        line = {
            "t": clock,
            "level": _LOG_LEVELS.get(int(level), str(level)),
            "name": node,
            "msg": msg,
        }
        with self._log_lock:
            self._logs.append(line)

    def ros_logs(self) -> list[dict[str, str]]:
        """Copy of the retained log lines, oldest first."""
        with self._log_lock:
            return list(self._logs)

    def set_phase(self, phase: str | None) -> None:
        """Latch ``/uav/flight_phase`` from the goal server."""
        if phase is None:
            return
        text = str(phase).strip()
        if text:
            self.phase = text

    async def fail(self, session: ControllerSession, reason: str) -> None:
        """Record a controller error and pause the world."""
        if session.error is None:
            session.error = reason
            log.error("%s controller error: %s; pausing", session.map.vehicle, reason)
        await self.world.set_paused(True)

    async def recover(self, session: ControllerSession) -> None:
        """Clear this session's error and resume once every session is clear."""
        if session.error is not None:
            log.info("%s controller back; clearing error", session.map.vehicle)
            session.error = None
        for other in self.vehicles.values():
            if other is session or other.client is not None or other.error is None:
                continue
            other.input.center()
            other.released = True
            other.error = None
            log.info("%s left uncontrolled; holding neutral", other.map.vehicle)
        if not any(item.error for item in self.vehicles.values()):
            await self.world.set_paused(False)

    async def release(self, session: ControllerSession) -> None:
        """The operator let go. Center the sticks and leave the world running."""
        session.input.center()
        session.released = True
        session.error = None
        log.info("%s controller released", session.map.vehicle)
        if not any(item.error for item in self.vehicles.values()):
            await self.world.set_paused(False)

    async def handle_message(self, session: ControllerSession, msg: dict[str, Any]) -> None:
        """Apply one page message: a release, a disconnect, or a new input frame."""
        if msg.get("type") == "control":
            await self.handle_control(session, msg)
            return
        if msg.get("type") == "release":
            await self.release(session)
            return
        if msg.get("type") != "input":
            return
        if not msg.get("connected", True):
            await self.fail(session, "the controller disconnected")
            return
        session.released = False
        session.source = msg.get("source", "gamepad")
        if session.source == "keyboard":
            session.input.set_keys(set(msg.get("keys", [])))
        else:
            session.input.set_gamepad(msg.get("axes", {}), msg.get("buttons", {}))
        session.last_input = time.monotonic()
        session.started = True
        await self.recover(session)

    async def handle_control(self, session: ControllerSession, msg: dict[str, Any]) -> None:
        """Handle one operator control action from the page."""
        action = msg.get("action")
        ok, reason = await self.run_control(action)
        if session.client is not None:
            await session.client.send(
                json.dumps({"type": "control_ack", "action": action, "ok": ok, "reason": reason})
            )

    async def run_control(self, action: str | None) -> tuple[bool, str]:
        """Run one control action. Mission actions do not need a stick session."""
        ok = False
        reason = ""
        if action == "pause":
            await self.world.set_paused(True)
            ok = True
        elif action == "resume":
            await self.world.set_paused(False)
            ok = True
        elif action == "step":
            ok = await self.world.step()
            if not ok:
                reason = "gz step unavailable"
        elif action in {"start_follow_car", "hover", "cancel"}:
            if self.mission is None:
                reason = "mission client unavailable"
            else:
                ok, reason = await self.mission.call(action)
                if ok:
                    reason = ""
        else:
            reason = f"unknown control action {action!r}"
        return ok, reason

    async def serve_client(self, ws: WebSocket) -> None:
        """Bind one WebSocket to the car and read its input until the page closes."""
        self.pages.add(ws)
        session: ControllerSession | None = None
        try:
            hello = json.loads(await ws.recv())
            name = hello.get("vehicle")
            if name not in self.vehicles:
                await ws.send(
                    json.dumps({"type": "refused", "reason": f"unknown vehicle {name!r}"})
                )
                return
            session = self.vehicles[name]
            if session.map.vehicle != "car":
                await ws.send(
                    json.dumps({"type": "refused", "reason": "this console controls the car"})
                )
                session = None
                return
            if session.client is not None:
                await ws.send(
                    json.dumps({"type": "refused", "reason": f"{name} already has a controller"})
                )
                session = None
                return
            session.client = ws
            session.released = False
            session.last_input = time.monotonic()
            log.info("%s controller connected", name)
            while True:
                await self.handle_message(session, json.loads(await ws.recv()))
        except (ConnectionClosed, json.JSONDecodeError) as exc:
            if session is not None and session.client is ws and not session.released:
                await self.fail(session, f"the control page disconnected ({exc})")
        finally:
            self.pages.discard(ws)
            if session is not None and session.client is ws:
                session.client = None
            await ws.close()

    def control_latches(self) -> dict[str, bool]:
        """Quad and car operator latches. True while that controller session is live."""
        return {"uav": self._held("quad"), "ugv": self._held("car")}

    def set_drive(self, active: bool, steer: float, throttle: float) -> None:
        """Latch the latest ``/ugv/drive_ff`` command for the car radio."""
        with self._drive_lock:
            self._drive_active = bool(active)
            self._drive_steer = float(steer)
            self._drive_throttle = float(throttle)

    def bind_latches(self, uav_pub: Any, ugv_pub: Any) -> None:
        """Publish ``/operator/uav_control_latch`` and ``/operator/ugv_control_latch``."""
        self._uav_latch_pub = uav_pub
        self._ugv_latch_pub = ugv_pub

    async def tick(self, dt: float) -> None:
        """Send the car radio, and fail a car controller that has gone quiet."""
        self._publish_latches()
        now = time.monotonic()
        for session in self.vehicles.values():
            if session.map.vehicle != "car":
                continue
            if session.released and session.client is None:
                continue
            if not session.started:
                continue
            if session.error is None and now - session.last_input > self.timeout:
                await self.fail(session, f"no input for {self.timeout:.1f} s")
            if session.error is not None:
                continue
            if session.source == "keyboard":
                session.input.step_keys(dt)
        self._send_car()

    def _held(self, name: str) -> bool:
        session = self.vehicles.get(name)
        return bool(
            session is not None
            and session.client is not None
            and not session.released
            and session.error is None
        )

    def _publish_latches(self) -> None:
        if self._uav_latch_pub is None or self._ugv_latch_pub is None:
            return
        from std_msgs.msg import Bool

        current = self.control_latches()
        for key, pub in (("uav", self._uav_latch_pub), ("ugv", self._ugv_latch_pub)):
            if self._latch_sent.get(key) is current[key]:
                continue
            pub.publish(Bool(data=current[key]))
            self._latch_sent[key] = current[key]

    def _send_car(self) -> None:
        """Operator sticks, the drive feedforward, or neutral, on the car radio."""
        car = self.vehicles.get("car")
        if car is None or car.radio is None:
            return
        with self._drive_lock:
            active, steer, throttle = self._drive_active, self._drive_steer, self._drive_throttle
        operator = car.input.pwm() if self._held("car") else None
        car.radio.send(
            select_car_pwm(
                operator_pwm=operator, drive_active=active, steer=steer, throttle=throttle
            )
        )
        car.sent += 1

    def status(self) -> dict[str, Any]:
        """Pause flag, mission, health, track, goal phase, and each controller session."""
        return {
            "type": "status",
            "paused": self.world.paused,
            "mission": None if self.mission is None else self.mission.state,
            "goal": None if self.mission is None else (self.mission.goal_phase or None),
            "health": self.health,
            "track": self.track,
            "phase": self.phase,
            "vehicles": {
                name: {
                    "connected": session.client is not None,
                    "error": session.error,
                    "source": session.source,
                    "pwm": session.input.pwm(),
                }
                for name, session in self.vehicles.items()
            },
        }

    async def run_loops(self) -> None:
        """Send RC on the control period and push status to every open page."""
        last = time.monotonic()
        next_status = last
        while True:
            await asyncio.sleep(SEND_PERIOD)
            now = time.monotonic()
            await self.tick(now - last)
            last = now
            if now >= next_status:
                next_status = now + STATUS_PERIOD
                text = json.dumps(self.status())
                for page in list(self.pages):
                    try:
                        await page.send(text)
                    except ConnectionClosed:
                        self.pages.discard(page)

    async def handle_connection(
        self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter
    ) -> None:
        """Serve one TCP client as a WebSocket, a camera stream, or a page file."""
        try:
            request = await reader.readuntil(b"\r\n\r\n")
        except (asyncio.IncompleteReadError, asyncio.LimitOverrunError, ConnectionError):
            writer.close()
            return
        lines = request.decode(errors="replace").split("\r\n")
        method, path, *_ = ([*lines[0].split(" "), "", ""])[:3]
        headers = _headers(lines[1:])
        if headers.get("upgrade", "").lower() == "websocket" and "sec-websocket-key" in headers:
            writer.write(handshake_response(headers["sec-websocket-key"]))
            await writer.drain()
            await self.serve_client(WebSocket(reader, writer))
            return
        route = path.split("?", 1)[0]
        if route.startswith("/camera/") and route.endswith(".mjpg"):
            await self.stream_camera(route[len("/camera/") : -len(".mjpg")], writer)
        elif route == "/config.json":
            self.send_body(writer, "200 OK", "application/json", json.dumps(self.config()).encode())
        elif route == "/status.json":
            self.send_body(writer, "200 OK", "application/json", json.dumps(self.status()).encode())
        elif route == "/logs.json":
            self.send_body(
                writer, "200 OK", "application/json", json.dumps(self.ros_logs()).encode()
            )
        elif route == "/mission" and method == "POST":
            await self.serve_mission(reader, request, writer)
        else:
            await self.serve_file(method, path, writer)

    async def serve_mission(
        self, reader: asyncio.StreamReader, request: bytes, writer: asyncio.StreamWriter
    ) -> None:
        """POST JSON {action: start_follow_car|hover|cancel}; no vehicle takeover needed."""
        headers = _headers(request.decode(errors="replace").split("\r\n")[1:])
        length = int(headers.get("content-length", "0") or "0")
        body = b""
        if length > 0:
            body = await reader.readexactly(length)
        try:
            msg = json.loads(body.decode() or "{}")
            action = msg.get("action")
        except (json.JSONDecodeError, UnicodeDecodeError):
            action = None
        ok, reason = await self.run_control(action)
        payload = json.dumps({"ok": ok, "action": action, "reason": reason}).encode()
        self.send_body(writer, "200 OK", "application/json", payload)

    def config(self) -> dict[str, Any]:
        """Camera names and each vehicle's keyboard and mode-switch layout."""
        return {
            "driver_cameras": list(DRIVER_CAMERAS),
            "raw_cameras": list(RAW_CAMERAS),
            "vehicles": {
                name: {
                    "keys": {
                        axis: {"negative": ka.negative, "positive": ka.positive}
                        for axis, ka in session.map.key_axes.items()
                    },
                    "mode_keys": session.map.key_buttons,
                    "mode": {
                        "channel": session.map.mode_channel,
                        "buttons": list(session.map.mode_buttons),
                        "positions": list(session.map.mode_buttons.values()),
                        "keys": [
                            session.map.key_buttons.get(b, "") for b in session.map.mode_buttons
                        ],
                        "slots": list(session.map.mode_slots or []),
                    },
                }
                for name, session in self.vehicles.items()
            },
        }

    @staticmethod
    def send_body(writer: asyncio.StreamWriter, status: str, ctype: str, body: bytes) -> None:
        """Write one HTTP response and close the connection."""
        writer.write(
            f"HTTP/1.1 {status}\r\nContent-Type: {ctype}\r\nCache-Control: no-store\r\n"
            f"Content-Length: {len(body)}\r\nConnection: close\r\n\r\n".encode()
            + body
        )
        writer.close()

    async def stream_camera(self, name: str, writer: asyncio.StreamWriter) -> None:
        """Stream one camera as multipart JPEG until the client disconnects."""
        if self.cameras is None:
            self.send_body(writer, "404 Not Found", "text/plain", b"cameras unavailable\n")
            return
        try:
            feed = self.cameras.feed(name)
        except RuntimeError as exc:
            log.error("%s", exc)
            feed = None
        if feed is None:
            self.send_body(writer, "404 Not Found", "text/plain", b"no such camera\n")
            return
        boundary = "frame"
        writer.write(
            (
                "HTTP/1.1 200 OK\r\nCache-Control: no-store\r\nConnection: close\r\n"
                f"Content-Type: multipart/x-mixed-replace; boundary={boundary}\r\n\r\n"
            ).encode()
        )
        loop = asyncio.get_running_loop()
        count = -1
        try:
            while True:
                count, jpeg = await loop.run_in_executor(None, feed.wait_next, count, 2.0)
                if jpeg is None:
                    continue
                writer.write(
                    f"--{boundary}\r\nContent-Type: image/jpeg\r\n"
                    f"Content-Length: {len(jpeg)}\r\n\r\n".encode()
                    + jpeg
                    + b"\r\n"
                )
                await writer.drain()
                await asyncio.sleep(1.0 / CAMERA_MAX_FPS)
        except ConnectionError:
            pass
        finally:
            writer.close()

    async def serve_file(self, method: str, path: str, writer: asyncio.StreamWriter) -> None:
        """Serve one file from the control page, or a 404 when it is not there."""
        rel = path.split("?", 1)[0].lstrip("/") or "index.html"
        target = (PAGE_DIR / rel).resolve()
        if method != "GET" or PAGE_DIR.resolve() not in target.parents or not target.is_file():
            body, status, ctype = b"not found\n", "404 Not Found", "text/plain"
        else:
            body, status = target.read_bytes(), "200 OK"
            ctype = mimetypes.guess_type(target.name)[0] or "application/octet-stream"
        writer.write(
            f"HTTP/1.1 {status}\r\nContent-Type: {ctype}\r\nCache-Control: no-store\r\n"
            f"Content-Length: {len(body)}\r\nConnection: close\r\n\r\n".encode()
            + body
        )
        await writer.drain()
        writer.close()


def _headers(lines: list[str]) -> dict[str, str]:
    """Header names in lower case, from the lines after the request line."""
    return {
        key.strip().lower(): value.strip()
        for key, _, value in (line.partition(":") for line in lines if line)
    }


def default_maps() -> list[Path]:
    """Map files shipped with the package."""
    try:
        from ament_index_python.packages import get_package_share_directory

        share = Path(get_package_share_directory("evader_operator"))
        return [share / "maps" / "car.toml"]
    except Exception:
        return [PAGE_DIR.parent / "maps" / "car.toml"]


def parse_args(argv: list[str] | None) -> Any:
    """Command line for the console process. ROS launch arguments are ignored."""
    ap = argparse.ArgumentParser(description=_DESCRIPTION)
    ap.add_argument("--map", action="append", help="vehicle map file (repeat)")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--timeout", type=float, default=2.0)
    ap.add_argument("--gz-controls", action="store_true", help="enable Gazebo pause/play/step")
    ap.add_argument("--gz-controls-host", default="127.0.0.1")
    ap.add_argument("--gz-controls-port", type=int, default=8091)
    ap.add_argument("--car-rc-backend", default="udp", choices=("udp", "radio"))
    ap.add_argument("--car-rc-udp-host", default="127.0.0.1")
    ap.add_argument("--car-rc-udp-port", type=int, default=5511)
    ap.add_argument("--car-rc-device", default="")
    ap.add_argument(
        "--no-ros",
        action="store_true",
        help="run without rclpy (HTTP/RC only; for unit tests)",
    )
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    # ROS 2 Node launch appends ``--ros-args …``; ignore those here.
    args, _unknown = ap.parse_known_args(argv)
    args.use_ros = not args.no_ros
    return args


def start_ros(use_ros: bool) -> tuple[Any, Any, Any, threading.Event | None]:
    """Create the node, camera feeds, and Gazebo command publisher."""
    if not use_ros:
        return None, None, None, None
    import rclpy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("operator_bridge")
    log.bind(node.get_logger())
    cameras = Cameras(node)
    gz_pub = node.create_publisher(String, "/sim/gz_controls/cmd", 10)
    stop = threading.Event()
    threading.Thread(
        target=_spin, args=(node, stop), daemon=True, name="operator_bridge_spin"
    ).start()
    return node, cameras, gz_pub, stop


def _spin(node: Any, stop: threading.Event) -> None:
    """Spin the ROS node until shutdown, then signal the asyncio server to stop."""
    import rclpy
    from rclpy.executors import ExternalShutdownException

    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass
    finally:
        stop.set()


def _subscribe_rosout(node: Any, console: OperatorConsole) -> None:
    """Copy ``/rosout`` into the console. QoS matches the rcl rosout publisher."""
    from rcl_interfaces.msg import Log
    from rclpy.duration import Duration
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1000,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        lifespan=Duration(seconds=10),
    )

    def _on_log(msg: Log) -> None:
        console.add_ros_log(
            int(msg.stamp.sec),
            int(msg.stamp.nanosec),
            int(msg.level),
            msg.name,
            msg.msg,
        )

    node.create_subscription(Log, "/rosout", _on_log, qos)


def _mission(node: Any) -> Any:
    """Goal-server client, or none when the process has no ROS node."""
    if node is None:
        return None
    from .mission_link import MissionLink

    return MissionLink(node)


def attach_ros(node: Any, console: OperatorConsole) -> None:
    """Subscribe to companion health, track, flight phase, and the drive command."""
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, String

    def _on_health(msg: String) -> None:
        try:
            console.set_health(json.loads(msg.data))
        except json.JSONDecodeError:
            log.warn("companion health JSON decode failed")

    latch = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(String, "/companion/health", _on_health, latch)
    console.bind_latches(
        node.create_publisher(Bool, "/operator/uav_control_latch", latch),
        node.create_publisher(Bool, "/operator/ugv_control_latch", latch),
    )
    _subscribe_rosout(node, console)

    try:
        from evader_interfaces.msg import FlightPhase, RoverDriveCommand, TrackStatus

        def _on_track(msg: TrackStatus) -> None:
            console.set_track(int(msg.state))

        def _on_phase(msg: FlightPhase) -> None:
            console.set_phase(str(msg.phase))

        def _on_drive(msg: RoverDriveCommand) -> None:
            console.set_drive(bool(msg.active), float(msg.steer), float(msg.throttle))

        node.create_subscription(TrackStatus, "/ugv/track_status", _on_track, 10)
        node.create_subscription(FlightPhase, "/uav/flight_phase", _on_phase, latch)
        node.create_subscription(RoverDriveCommand, "/ugv/drive_ff", _on_drive, latch)
    except ImportError:
        log.warn("evader_interfaces unavailable; track/phase/drive status omitted")


async def run_console(
    console: OperatorConsole,
    host: str,
    port: int,
    stop: threading.Event | None = None,
) -> None:
    """Serve HTTP/WebSocket and run the send/status loops."""
    server = await asyncio.start_server(console.handle_connection, host, port)
    log.info("control page on http://%s:%d/", host, port)
    async with server:
        tasks = [
            asyncio.create_task(server.serve_forever()),
            asyncio.create_task(console.run_loops()),
        ]
        if stop is not None:
            tasks.append(asyncio.create_task(asyncio.to_thread(stop.wait)))
        try:
            await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for task in tasks:
                task.cancel()
            server.close()
            await server.wait_closed()


def _shutdown(node: Any) -> None:
    """Destroy the node when this process still owns the ROS context."""
    if node is None:
        return
    import rclpy

    node.destroy_node()
    # Launch may already have shut the context down on SIGINT.
    if rclpy.ok():
        rclpy.shutdown()


def main(argv: list[str] | None = None) -> None:
    """Parse arguments, start ROS when available, and run the console."""
    args = parse_args(argv)
    map_paths = [Path(p) for p in args.map] if args.map else default_maps()
    maps = [ChannelMap.load(p) for p in map_paths]
    node, cameras, gz_pub, stop = start_ros(args.use_ros)
    car_radio = make_car_radio(
        args.car_rc_backend,
        host=args.car_rc_udp_host,
        port=args.car_rc_udp_port,
        device=args.car_rc_device,
    )
    world = WorldControl(
        enabled=args.gz_controls,
        udp_host=args.gz_controls_host,
        udp_port=args.gz_controls_port,
        ros_pub=gz_pub,
    )
    console = OperatorConsole(
        maps,
        world,
        args.timeout,
        cameras=cameras,
        car_radio=car_radio,
        mission=_mission(node),
    )
    if node is not None:
        attach_ros(node, console)
    try:
        asyncio.run(run_console(console, args.host, args.port, stop=stop))
    except (KeyboardInterrupt, asyncio.CancelledError):
        pass
    finally:
        _shutdown(node)


if __name__ == "__main__":
    main()
