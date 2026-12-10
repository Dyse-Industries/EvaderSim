"""Operator console: browser controllers in, ROS/MAVROS and car radio out.

Each browser tab controls one vehicle over a WebSocket. Every 20 ms the bridge
sends that vehicle's 16 channel pulse widths: the quad through MAVROS
``rc/override``, the car through the quad-mounted RC radio (UDP to SITL in sim).

Losing a controller is a simulator error when Gazebo controls are enabled: the
bridge stops sending for that vehicle, pauses the world, and tells every open
page. In the field the pause path is a no-op.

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
from .car_radio import CarRcRadio, UdpCarRcRadio, make_car_radio
from .channel_map import ChannelMap, VehicleInput
from .gz_client import WorldControl
from .mjpeg_camera_feeds import DRIVER_CAMERAS, RAW_CAMERAS, Cameras
from .rover_arm_authority import RoverArmAuthority

SEND_PERIOD = 0.02
STATUS_PERIOD = 0.1
TRACK_NAMES = {0: "ACQUIRING", 1: "LOCKED", 2: "COASTING", 3: "LOST"}
LOG_LIMIT = 400
_LOG_LEVELS = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}
CAMERA_MAX_FPS = 20
PAGE_DIR = Path(__file__).parent / "page"


def default_maps() -> list[Path]:
    """Map files shipped with the package."""
    try:
        from ament_index_python.packages import get_package_share_directory

        share = Path(get_package_share_directory("evader_operator"))
        return [share / "maps" / "quad.toml", share / "maps" / "car.toml"]
    except Exception:
        return [PAGE_DIR.parent / "maps" / "quad.toml", PAGE_DIR.parent / "maps" / "car.toml"]


@dataclass
class Vehicle:
    """One vehicle's map, input, controller connection, and outputs."""

    map: ChannelMap
    input: VehicleInput
    client: WebSocket | None = None
    source: str = "gamepad"
    last_input: float = 0.0
    started: bool = False
    released: bool = False
    error: str | None = None
    sent: int = 0
    link: Any | None = None
    radio: CarRcRadio | None = None


class Bridge:
    """Control pages in, vehicle RC out, and a paused world on a lost controller."""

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
        """Build one vehicle per map and attach the car radio when given."""
        self.vehicles = {m.vehicle: Vehicle(m, VehicleInput(m)) for m in maps}
        self.world = world
        self.timeout = timeout
        self.pages: set[WebSocket] = set()
        self.cameras = cameras
        self.mission = mission
        self.health: dict[str, Any] = {"level": "ok", "checks": []}
        self.track: str | None = None
        self._logs: deque[dict[str, str]] = deque(maxlen=LOG_LIMIT)
        self._log_lock = threading.Lock()
        self.phase: str | None = None
        self.rover_arm = RoverArmAuthority()
        if car_radio is not None and "car" in self.vehicles:
            self.vehicles["car"].radio = car_radio
        else:
            for v in self.vehicles.values():
                if v.map.vehicle == "car" and v.radio is None:
                    v.radio = UdpCarRcRadio("127.0.0.1", v.map.sitl_rc_port)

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

    async def fail(self, v: Vehicle, reason: str) -> None:
        """Record a controller error and pause the world."""
        if v.error is None:
            v.error = reason
            log.error("%s controller error: %s; pausing", v.map.vehicle, reason)
        await self.world.set_paused(True)

    async def recover(self, v: Vehicle) -> None:
        """Clear this vehicle's error and resume once every vehicle is clear."""
        if v.error is not None:
            log.info("%s controller back; clearing error", v.map.vehicle)
            v.error = None
        for other in self.vehicles.values():
            if other is v or other.client is not None or other.error is None:
                continue
            other.input.center()
            other.released = True
            other.error = None
            log.info("%s left uncontrolled; holding neutral", other.map.vehicle)
        if not any(x.error for x in self.vehicles.values()):
            await self.world.set_paused(False)

    async def release(self, v: Vehicle) -> None:
        """The operator let go of this vehicle. Stop it, leave the world running."""
        v.input.center()
        v.released = True
        v.error = None
        log.info("%s controller released", v.map.vehicle)
        if not any(x.error for x in self.vehicles.values()):
            await self.world.set_paused(False)

    def prepare_takeover(self, v: Vehicle) -> None:
        """Hand an armed copter to the pilot at mid throttle; prefer Loiter."""
        link = v.link
        if link is None or not link.armed or v.map.mode_set != "copter":
            return
        v.input.axes["left_y"] = 0.0
        pilot = {"Stabilize", "AltHold", "Loiter", "PosHold", "Sport", "Acro"}
        mode = getattr(link, "mode", None) or ""
        # MAVROS reports GUIDED; map slots use Guided.
        normalized = mode[:1].upper() + mode[1:].lower() if mode.isupper() else mode
        if mode.upper() == "GUIDED":
            normalized = "Guided"
        elif mode.upper() == "LOITER":
            normalized = "Loiter"
        want = normalized if normalized in pilot else "Loiter"
        if link.slots and want in link.slots:
            index = link.slots.index(want)
            positions = list(v.map.mode_buttons.values())
            if index < len(positions):
                v.input.mode_pwm = positions[index]
                log.info(
                    "%s takeover from %s: %s, throttle centered",
                    v.map.vehicle,
                    mode,
                    want,
                )
                return
        log.info("%s takeover: throttle centered", v.map.vehicle)

    async def handle_message(self, v: Vehicle, msg: dict) -> None:
        """Apply one page message: a release, a disconnect, or a new input frame."""
        if msg.get("type") == "control":
            await self.handle_control(v, msg)
            return
        if msg.get("type") == "release":
            await self.release(v)
            return
        if msg.get("type") != "input":
            return
        if not msg.get("connected", True):
            await self.fail(v, "the controller disconnected")
            return
        v.released = False
        v.source = msg.get("source", "gamepad")
        if v.source == "keyboard":
            v.input.set_keys(set(msg.get("keys", [])))
        else:
            v.input.set_gamepad(msg.get("axes", {}), msg.get("buttons", {}))
        v.last_input = time.monotonic()
        v.started = True
        await self.recover(v)

    async def handle_control(self, v: Vehicle, msg: dict) -> None:
        """Handle one operator control action from the page."""
        action = msg.get("action")
        ok, reason = await self.run_control(action, v)
        if v.client is not None:
            await v.client.send(
                json.dumps(
                    {
                        "type": "control_ack",
                        "action": action,
                        "ok": ok,
                        "reason": reason,
                    }
                )
            )

    async def run_control(self, action: str | None, v: Vehicle | None = None) -> tuple[bool, str]:
        """Run one control action. Mission actions do not need a vehicle link."""
        ok = False
        reason = ""
        if action in {"arm", "disarm"}:
            if v is None or v.link is None or not hasattr(v.link, "arm"):
                reason = "status link unavailable for this vehicle"
            else:
                ok = await v.link.arm(action == "arm")
                if not ok:
                    reason = "arming service not ready"
        elif action == "pause":
            await self.world.set_paused(True)
            ok = True
        elif action == "resume":
            await self.world.set_paused(False)
            ok = True
        elif action == "step":
            ok = await self.world.step()
            if not ok:
                reason = "gz step unavailable"
        elif action in {"start_follow_car", "hover", "cancel_and_land"}:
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
        """Bind one WebSocket to a vehicle and read its input until the page closes."""
        self.pages.add(ws)
        v: Vehicle | None = None
        try:
            hello = json.loads(await ws.recv())
            name = hello.get("vehicle")
            if name not in self.vehicles:
                await ws.send(
                    json.dumps({"type": "refused", "reason": f"unknown vehicle {name!r}"})
                )
                return
            v = self.vehicles[name]
            if v.client is not None:
                await ws.send(
                    json.dumps({"type": "refused", "reason": f"{name} already has a controller"})
                )
                v = None
                return
            v.client = ws
            v.released = False
            v.last_input = time.monotonic()
            self.prepare_takeover(v)
            log.info("%s controller connected", name)
            while True:
                await self.handle_message(v, json.loads(await ws.recv()))
        except (ConnectionClosed, json.JSONDecodeError) as exc:
            if v is not None and v.client is ws and not v.released:
                await self.fail(v, f"the control page disconnected ({exc})")
        finally:
            self.pages.discard(ws)
            if v is not None and v.client is ws:
                v.client = None
            await ws.close()

    async def tick(self, dt: float) -> None:
        """Send each live vehicle's RC, and fail one that has gone quiet."""
        await self._apply_rover_arm()
        # DISARM with no car controller still needs idle RC so SITL cannot latch throttle.
        car = self.vehicles.get("car")
        if (
            car is not None
            and self.rover_arm.desired_armed() is False
            and car.client is None
            and not car.started
        ):
            car.input.center()
            self._send(car)
        now = time.monotonic()
        for v in self.vehicles.values():
            if v.released and v.client is None:
                self._send(v)
                continue
            if not v.started:
                continue
            if v.error is None and now - v.last_input > self.timeout:
                await self.fail(v, f"no input for {self.timeout:.1f} s")
            if v.error is not None:
                continue
            if v.source == "keyboard":
                v.input.step_keys(dt)
            self._send(v)

    async def _apply_rover_arm(self) -> None:
        """Force ugv arm/disarm to match the latched RoverArmCommand."""
        want = self.rover_arm.desired_armed()
        if want is None:
            return
        car = self.vehicles.get("car")
        if car is None or car.link is None or not hasattr(car.link, "arm"):
            return
        if car.link.armed is None or bool(car.link.armed) == want:
            return
        await car.link.arm(want)

    def _send(self, v: Vehicle) -> None:
        pwm = v.input.pwm()
        if v.map.vehicle == "car":
            pwm = self.rover_arm.gate_pwm(pwm)
        if v.radio is not None:
            v.radio.send(pwm)
        elif v.link is not None and hasattr(v.link, "send_rc"):
            v.link.send_rc(pwm)
        v.sent += 1

    def status(self) -> dict:
        """Pause flag, mission, health, track, goal phase, and each vehicle's link."""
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
                    "connected": v.client is not None,
                    "error": v.error,
                    "source": v.source,
                    "pwm": v.input.pwm(),
                    "armed": None if v.link is None else v.link.armed,
                    "mode": None if v.link is None else v.link.mode,
                    "modes": None if v.link is None else v.link.slots,
                    "battery_pct": None if v.link is None else v.link.battery_pct,
                    "voltage_v": None if v.link is None else v.link.voltage_v,
                }
                for name, v in self.vehicles.items()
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
        headers = {
            k.strip().lower(): val.strip()
            for k, _, val in (line.partition(":") for line in lines[1:] if line)
        }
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
        """POST JSON {action: start_follow_car|hover|cancel_and_land}; no vehicle takeover needed."""
        headers = {
            k.strip().lower(): val.strip()
            for k, _, val in (
                line.partition(":")
                for line in request.decode(errors="replace").split("\r\n")[1:]
                if line
            )
        }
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

    def config(self) -> dict:
        """Camera names and each vehicle's keyboard and mode-switch layout."""
        return {
            "driver_cameras": list(DRIVER_CAMERAS),
            "raw_cameras": list(RAW_CAMERAS),
            "vehicles": {
                name: {
                    "keys": {
                        axis: {"negative": ka.negative, "positive": ka.positive}
                        for axis, ka in v.map.key_axes.items()
                    },
                    "mode_keys": v.map.key_buttons,
                    "mode": {
                        "channel": v.map.mode_channel,
                        "buttons": list(v.map.mode_buttons),
                        "positions": list(v.map.mode_buttons.values()),
                        "keys": [v.map.key_buttons.get(b, "") for b in v.map.mode_buttons],
                    },
                }
                for name, v in self.vehicles.items()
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


def _subscribe_rosout(node: Any, bridge: Bridge) -> None:
    """Copy ``/rosout`` into the bridge. QoS matches the rcl rosout publisher."""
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
        bridge.add_ros_log(
            int(msg.stamp.sec),
            int(msg.stamp.nanosec),
            int(msg.level),
            msg.name,
            msg.msg,
        )

    node.create_subscription(Log, "/rosout", _on_log, qos)


def _spin(node: Any, stop: threading.Event) -> None:
    """Spin the ROS node until shutdown, then signal the asyncio bridge to stop."""
    import rclpy
    from rclpy.executors import ExternalShutdownException

    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass
    finally:
        stop.set()


async def run_bridge(
    bridge: Bridge,
    host: str,
    port: int,
    stop: threading.Event | None = None,
) -> None:
    """Serve HTTP/WebSocket and run the send/status loops."""
    server = await asyncio.start_server(bridge.handle_connection, host, port)
    log.info("control page on http://%s:%d/", host, port)
    async with server:
        tasks = [
            asyncio.create_task(server.serve_forever()),
            asyncio.create_task(bridge.run_loops()),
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


def main(argv: list[str] | None = None) -> None:  # noqa: PLR0915
    """Parse arguments, start ROS when available, and run the bridge."""
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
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
    ap.add_argument("--uav-mavros", default="/uav/mavros")
    ap.add_argument("--ugv-mavros", default="/ugv/mavros")
    ap.add_argument(
        "--no-ros",
        action="store_true",
        help="run without rclpy (HTTP/RC only; for unit tests)",
    )
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    # ROS 2 Node launch appends ``--ros-args …``; ignore those here.
    args, _unknown = ap.parse_known_args(argv)
    args.use_ros = not args.no_ros

    map_paths = [Path(p) for p in args.map] if args.map else default_maps()
    maps = [ChannelMap.load(p) for p in map_paths]

    node = None
    cameras = None
    gz_pub = None
    stop: threading.Event | None = None
    if args.use_ros:
        import rclpy
        from std_msgs.msg import String

        rclpy.init()
        node = rclpy.create_node("operator_bridge")
        log.bind(node.get_logger())
        cameras = Cameras(node)
        gz_pub = node.create_publisher(String, "/sim/gz_controls/cmd", 10)
        stop = threading.Event()

        spin_thread = threading.Thread(
            target=_spin, args=(node, stop), daemon=True, name="operator_bridge_spin"
        )
        spin_thread.start()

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
    mission = None
    if node is not None:
        from .mission_link import MissionLink

        mission = MissionLink(node)
    bridge = Bridge(
        maps, world, args.timeout, cameras=cameras, car_radio=car_radio, mission=mission
    )
    if node is not None:
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        from .mavros_link import MavrosLink

        def _on_health(msg: String) -> None:
            try:
                bridge.set_health(json.loads(msg.data))
            except json.JSONDecodeError:
                log.warn("companion health JSON decode failed")

        latch = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(String, "/companion/health", _on_health, latch)
        _subscribe_rosout(node, bridge)

        try:
            from evader_interfaces.msg import FlightPhase, RoverArmCommand, TrackStatus

            def _on_track(msg: TrackStatus) -> None:
                bridge.set_track(int(msg.state))

            def _on_phase(msg: FlightPhase) -> None:
                bridge.set_phase(str(msg.phase))

            def _on_rover_arm(msg: RoverArmCommand) -> None:
                bridge.rover_arm.set_command(int(msg.command))

            node.create_subscription(TrackStatus, "/ugv/track_status", _on_track, 10)
            node.create_subscription(FlightPhase, "/uav/flight_phase", _on_phase, latch)
            node.create_subscription(
                RoverArmCommand, "/uav/rover_arm_command", _on_rover_arm, latch
            )
        except ImportError:
            log.warn("evader_interfaces unavailable; track/phase/rover_arm status omitted")

        for v in bridge.vehicles.values():
            if not v.map.mode_set:
                continue
            ns = args.uav_mavros if v.map.vehicle == "quad" else args.ugv_mavros
            # Car status when telem is up; car sticks still use the radio.
            v.link = MavrosLink(node, ns, v.map.mode_set, v.map.mode_slots)

    try:
        asyncio.run(run_bridge(bridge, args.host, args.port, stop=stop))
    except (KeyboardInterrupt, asyncio.CancelledError):
        pass
    finally:
        if node is not None:
            import rclpy

            node.destroy_node()
            # Launch may already have shut the context down on SIGINT.
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
