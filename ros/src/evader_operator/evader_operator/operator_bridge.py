"""Operator console: browser controller in, rover radio out.

The page controls the rover. Every 20 ms the console sends that rover's pulse widths
through the quad-mounted RC radio (UDP to SITL in sim). While the rover session is
held, those are the operator's sticks. Otherwise the frame is ``/ugv/drive_ff``
while a drive is active, and neutral otherwise.

Follow, hover, cancel, and land are actions on the quad goal server. Sending one
clears the quad latch first. The rover latch is held while the rover session is
held, and either latch can also be held from the page. The console does not open
a MAVLink or MAVROS client. Quad stick control waits on an interface from that
server. Armed state is the latest ``/uav/mavros/state`` and ``/ugv/mavros/state``.

Losing the rover controller is a simulator error when Gazebo controls are enabled:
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
from .channel_map import ChannelMap, VehicleInput
from .gz_client import WorldControl
from .mjpeg_camera_feeds import Cameras
from .rover_radio import RoverRcRadio, UdpRoverRcRadio, make_rover_radio, select_rover_pwm
from .shutdown_hold import install_shutdown_hold

SEND_PERIOD = 0.02
STATUS_PERIOD = 0.1
# The goal server applies a latch on its own executor. After a send publishes a
# clear, wait this long so the goal is not still rejected for the old latch.
LATCH_SETTLE_S = 0.05
_LATCH_KEYS = {"uav": "uav", "quad": "uav", "ugv": "ugv", "rover": "ugv"}
_QUAD_ACTIONS = frozenset({"start_follow_rover", "hover", "cancel", "land"})
TRACK_NAMES = {0: "ACQUIRING", 1: "LOCKED", 2: "COASTING", 3: "LOST"}
LOG_LIMIT = 400
_LOG_LEVELS = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}
PAGE_DIR = Path(__file__).parent / "page"
_DESCRIPTION = "Operator console: browser controller in, rover radio out."


@dataclass
class ControllerSession:
    """One channel map, its sticks, the browser socket, and the rover radio."""

    map: ChannelMap
    input: VehicleInput
    client: WebSocket | None = None
    source: str = "gamepad"
    last_input: float = 0.0
    started: bool = False
    released: bool = False
    error: str | None = None
    sent: int = 0
    radio: RoverRcRadio | None = None


class OperatorConsole:
    """Pages in, rover radio out, and a paused world when the rover controller drops."""

    def __init__(
        self,
        rover_map: ChannelMap,
        world: WorldControl,
        timeout: float,
        *,
        cameras: Cameras | None = None,
        rover_radio: RoverRcRadio | None = None,
        mission: Any | None = None,
    ) -> None:
        """Hold the rover controller session and attach its radio."""
        self.rover = ControllerSession(rover_map, VehicleInput(rover_map))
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
        self._explicit_latch: dict[str, bool] = {"uav": False, "ugv": False}
        self._vehicle_state: dict[str, dict[str, bool] | None] = {"uav": None, "ugv": None}
        if rover_radio is not None:
            self.rover.radio = rover_radio
        else:
            self.rover.radio = UdpRoverRcRadio("127.0.0.1", rover_map.sitl_rc_port)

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

    def set_vehicle_state(self, vehicle: str, *, connected: bool, armed: bool) -> None:
        """Store the latest MAVROS link and arm flag for one vehicle."""
        key = _LATCH_KEYS.get(str(vehicle).strip().lower())
        if key is None:
            return
        self._vehicle_state[key] = {"connected": bool(connected), "armed": bool(armed)}

    async def fail(self, session: ControllerSession, reason: str) -> None:
        """Record a controller error and pause the world."""
        if session.error is None:
            session.error = reason
            log.error("rover controller error: %s; pausing", reason)
        await self.world.set_paused(True)

    async def recover(self, session: ControllerSession) -> None:
        """Clear the rover controller error and resume the world."""
        if session.error is not None:
            log.info("rover controller back; clearing error")
            session.error = None
        await self.world.set_paused(False)

    async def release(self, session: ControllerSession) -> None:
        """The operator let go. Center the sticks and leave the world running."""
        session.input.center()
        session.released = True
        session.error = None
        self._explicit_latch["ugv"] = False
        log.info("rover controller released")
        await self.world.set_paused(False)
        self._publish_latches()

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
        options = msg.get("options") if isinstance(msg.get("options"), dict) else None
        ok, reason = await self.run_control(action, options)
        if session.client is not None:
            await session.client.send(
                json.dumps({"type": "control_ack", "action": action, "ok": ok, "reason": reason})
            )

    def _action_vehicle(self, action: str | None) -> str | None:
        if self.mission is not None and hasattr(self.mission, "vehicle_for"):
            return self.mission.vehicle_for(action)
        return "uav" if action in _QUAD_ACTIONS else None

    async def run_control(
        self, action: str | None, options: dict[str, Any] | None = None
    ) -> tuple[bool, str]:
        """Run one control action. Mission actions do not need a stick session.

        A registered vehicle action validates ``options`` before clearing that
        vehicle's latch and sending the goal.
        """
        ok = False
        reason = ""
        if action == "pause":
            await self.world.set_paused(True)
            return True, ""
        if action == "resume":
            await self.world.set_paused(False)
            return True, ""
        if action == "step":
            ok = await self.world.step()
            return ok, "" if ok else "gz step unavailable"
        vehicle = self._action_vehicle(action)
        if vehicle is not None:
            if self.mission is None:
                await self._clear_latch(vehicle)
                return False, "mission client unavailable"
            if options and hasattr(self.mission, "build_goal"):
                try:
                    self.mission.build_goal(str(action), options)
                except ValueError as exc:
                    return False, str(exc)
            await self._clear_latch(vehicle)
            if options is not None:
                ok, reason = await self.mission.call(action, options)
            else:
                ok, reason = await self.mission.call(action)
            return ok, "" if ok else reason
        return False, f"unknown control action {action!r}"

    async def serve_client(self, ws: WebSocket) -> None:
        """Bind one WebSocket to the rover and read its input until the page closes."""
        self.pages.add(ws)
        session: ControllerSession | None = None
        try:
            hello = json.loads(await ws.recv())
            if hello.get("vehicle") != "rover":
                await ws.send(
                    json.dumps({"type": "refused", "reason": "this console controls the rover"})
                )
                return
            session = self.rover
            if session.client is not None:
                await ws.send(
                    json.dumps({"type": "refused", "reason": "the rover already has a controller"})
                )
                session = None
                return
            session.client = ws
            session.released = False
            session.last_input = time.monotonic()
            log.info("rover controller connected")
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
        """Quad and rover operator latches.

        The rover latch is held while the rover session is held, or while the page
        holds it on its own. Releasing the session clears both. The quad latch is
        only the page hold, and a quad action clears it.
        """
        return {
            "uav": bool(self._explicit_latch["uav"]),
            "ugv": bool(self._explicit_latch["ugv"] or self._rover_held()),
        }

    async def set_latch(self, vehicle: str, held: bool) -> str | None:
        """Hold or clear one operator latch. Returns the canonical vehicle, or None."""
        key = _LATCH_KEYS.get(str(vehicle).strip().lower())
        if key is None:
            return None
        if held:
            self._explicit_latch[key] = True
            self._publish_latches()
            return key
        await self._clear_latch(key)
        return key

    async def _clear_latch(self, vehicle: str) -> None:
        """Publish one latch clear. A held rover session is released with it."""
        was_held = self.control_latches()[vehicle]
        self._explicit_latch[vehicle] = False
        if vehicle == "ugv" and self._rover_held():
            await self.release(self.rover)
        else:
            self._publish_latches()
        if was_held:
            await asyncio.sleep(LATCH_SETTLE_S)

    def set_drive(self, active: bool, steer: float, throttle: float) -> None:
        """Latch the latest ``/ugv/drive_ff`` command for the rover radio."""
        with self._drive_lock:
            self._drive_active = bool(active)
            self._drive_steer = float(steer)
            self._drive_throttle = float(throttle)

    def bind_latches(self, uav_pub: Any, ugv_pub: Any) -> None:
        """Publish ``/operator/uav_control_latch`` and ``/operator/ugv_control_latch``."""
        self._uav_latch_pub = uav_pub
        self._ugv_latch_pub = ugv_pub

    async def tick(self, dt: float) -> None:
        """Send the rover radio, and fail a rover controller that has gone quiet."""
        self._publish_latches()
        session = self.rover
        now = time.monotonic()
        quiet = session.released and session.client is None
        if session.started and not quiet:
            if session.error is None and now - session.last_input > self.timeout:
                await self.fail(session, f"no input for {self.timeout:.1f} s")
            if session.error is None and session.source == "keyboard":
                session.input.step_keys(dt)
        self._send_rover()

    def _rover_held(self) -> bool:
        session = self.rover
        return bool(session.client is not None and not session.released and session.error is None)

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

    def _send_rover(self) -> None:
        """Operator sticks, the drive feedforward, or neutral, on the rover radio."""
        rover = self.rover
        if rover.radio is None:
            return
        with self._drive_lock:
            active, steer, throttle = self._drive_active, self._drive_steer, self._drive_throttle
        operator = rover.input.pwm() if self._rover_held() else None
        rover.radio.send(
            select_rover_pwm(
                operator_pwm=operator, drive_active=active, steer=steer, throttle=throttle
            )
        )
        rover.sent += 1

    def _vehicle_status(self, key: str) -> dict[str, bool | None]:
        """Armed flag and link for one vehicle. Both are None until MAVROS state arrives."""
        state = self._vehicle_state[key]
        if state is None:
            return {"armed": None, "connected": None}
        return {"armed": state["armed"], "connected": state["connected"]}

    def status(self) -> dict[str, Any]:
        """Pause flag, mission, health, track, goal phase, arming, latches, and the rover controller."""
        session = self.rover
        return {
            "type": "status",
            "paused": self.world.paused,
            "mission": None if self.mission is None else self.mission.state,
            "goal": None if self.mission is None else (self.mission.goal_phase or None),
            "health": self.health,
            "track": self.track,
            "phase": self.phase,
            "latches": self.control_latches(),
            "vehicles": {
                "rover": self._vehicle_status("ugv"),
                "quad": self._vehicle_status("uav"),
            },
            "rover": {
                "connected": session.client is not None,
                "error": session.error,
                "source": session.source,
                "pwm": session.input.pwm(),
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
        elif route == "/latch" and method == "POST":
            await self.serve_latch(reader, request, writer)
        else:
            await self.serve_file(method, path, writer)

    async def _read_json(
        self, reader: asyncio.StreamReader, request: bytes
    ) -> dict[str, Any] | None:
        """JSON object from a POST body. None when the body is not an object."""
        headers = _headers(request.decode(errors="replace").split("\r\n")[1:])
        length = int(headers.get("content-length", "0") or "0")
        body = b""
        if length > 0:
            body = await reader.readexactly(length)
        try:
            msg = json.loads(body.decode() or "{}")
        except (json.JSONDecodeError, UnicodeDecodeError):
            return None
        return msg if isinstance(msg, dict) else None

    async def serve_mission(
        self, reader: asyncio.StreamReader, request: bytes, writer: asyncio.StreamWriter
    ) -> None:
        """POST JSON {action: ..., options?: {...}}; no takeover needed."""
        msg = await self._read_json(reader, request)
        action = None if msg is None else msg.get("action")
        raw_opts = None if msg is None else msg.get("options")
        if raw_opts is not None and not isinstance(raw_opts, dict):
            payload = json.dumps(
                {"ok": False, "action": action, "reason": "options must be an object"}
            ).encode()
            self.send_body(writer, "200 OK", "application/json", payload)
            return
        ok, reason = await self.run_control(action, raw_opts)
        payload = json.dumps({"ok": ok, "action": action, "reason": reason}).encode()
        self.send_body(writer, "200 OK", "application/json", payload)

    async def serve_latch(
        self, reader: asyncio.StreamReader, request: bytes, writer: asyncio.StreamWriter
    ) -> None:
        """POST JSON {vehicle: uav|ugv, held: bool}. The page may latch either vehicle."""
        msg = await self._read_json(reader, request) or {}
        key = await self.set_latch(str(msg.get("vehicle") or ""), bool(msg.get("held")))
        if key is None:
            payload = json.dumps(
                {
                    "ok": False,
                    "vehicle": msg.get("vehicle"),
                    "held": None,
                    "reason": "unknown vehicle",
                }
            ).encode()
        else:
            payload = json.dumps(
                {"ok": True, "vehicle": key, "held": self.control_latches()[key], "reason": ""}
            ).encode()
        self.send_body(writer, "200 OK", "application/json", payload)

    def config(self) -> dict[str, Any]:
        """Rover keyboard/mode-switch layout and registered action option schemas."""
        session = self.rover
        actions = (
            self.mission.schemas()
            if self.mission is not None and hasattr(self.mission, "schemas")
            else []
        )
        return {
            "rover": {
                "keys": {
                    axis: {"negative": ka.negative, "positive": ka.positive}
                    for axis, ka in session.map.key_axes.items()
                },
                "mode_keys": session.map.key_buttons,
                "mode": {
                    "channel": session.map.mode_channel,
                    "buttons": list(session.map.mode_buttons),
                    "positions": list(session.map.mode_buttons.values()),
                    "keys": [session.map.key_buttons.get(b, "") for b in session.map.mode_buttons],
                    "slots": list(session.map.mode_slots or []),
                },
            },
            "actions": actions,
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
        return [share / "maps" / "rover.toml"]
    except Exception:
        return [PAGE_DIR.parent / "maps" / "rover.toml"]


def parse_args(argv: list[str] | None) -> Any:
    """Command line for the console process. ROS launch arguments are ignored."""
    ap = argparse.ArgumentParser(description=_DESCRIPTION)
    ap.add_argument(
        "--map", action="append", help="rover channel map (repeat; exactly one rover map)"
    )
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--timeout", type=float, default=2.0)
    ap.add_argument("--gz-controls", action="store_true", help="enable Gazebo pause/play/step")
    ap.add_argument("--gz-controls-host", default="127.0.0.1")
    ap.add_argument("--gz-controls-port", type=int, default=8091)
    ap.add_argument("--rover-rc-backend", default="udp", choices=("udp", "radio"))
    ap.add_argument("--rover-rc-udp-host", default="127.0.0.1")
    ap.add_argument("--rover-rc-udp-port", type=int, default=5511)
    ap.add_argument("--rover-rc-device", default="")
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
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    # Launch's SIGINT must not tear the page down while a goal server is still landing.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("operator_bridge")
    install_shutdown_hold(node, rclpy.try_shutdown)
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


def _subscribe_arm_state(node: Any, console: OperatorConsole) -> None:
    """Copy ``armed`` and ``connected`` from each vehicle's MAVROS state."""
    try:
        from mavros_msgs.msg import State
    except ImportError:
        log.warn("mavros_msgs unavailable; armed status omitted")
        return

    def _on_state(vehicle: str) -> Any:
        """Callback for one vehicle's MAVROS state."""

        def _cb(msg: Any) -> None:
            console.set_vehicle_state(vehicle, connected=bool(msg.connected), armed=bool(msg.armed))

        return _cb

    node.create_subscription(State, "/uav/mavros/state", _on_state("uav"), 10)
    node.create_subscription(State, "/ugv/mavros/state", _on_state("ugv"), 10)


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
    _subscribe_arm_state(node, console)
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
    rover_maps = [m for m in (ChannelMap.load(p) for p in map_paths) if m.vehicle == "rover"]
    if len(rover_maps) != 1:
        raise SystemExit("operator_bridge needs one rover channel map")
    node, cameras, gz_pub, stop = start_ros(args.use_ros)
    rover_radio = make_rover_radio(
        args.rover_rc_backend,
        host=args.rover_rc_udp_host,
        port=args.rover_rc_udp_port,
        device=args.rover_rc_device,
    )
    world = WorldControl(
        enabled=args.gz_controls,
        udp_host=args.gz_controls_host,
        udp_port=args.gz_controls_port,
        ros_pub=gz_pub,
    )
    console = OperatorConsole(
        rover_maps[0],
        world,
        args.timeout,
        cameras=cameras,
        rover_radio=rover_radio,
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
