"""Operator input bridge: browser controllers in, SITL RC input packets out.

Each browser tab controls one vehicle over a WebSocket. Every 20 ms the bridge
sends each connected vehicle's 16 channel pulse widths to that vehicle's SITL
RC input port, the same path a receiver uses on the real flight controller.

Losing a controller is a simulator error, not a training event: the bridge
stops sending for that vehicle, pauses the Gazebo world (both SITL instances
run in lockstep with it, so they stop too) and tells every open page. When the
operator reconnects and input arrives again, the error clears and the world
resumes.

The page also reads each vehicle's second MAVLink port for the armed flag
and the flight mode, and names the six mode-switch positions from that
vehicle's mode parameters. That connection sends heartbeats and parameter
reads only.

    python3 -m evader_web_ui.bridge --map evader_web_ui/maps/quad.toml --map evader_web_ui/maps/car.toml
"""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import mimetypes
import socket
import time
from dataclasses import dataclass
from pathlib import Path

from .camera import DRIVER_CAMERAS, RAW_CAMERAS, Cameras
from .channel_map import ChannelMap, VehicleInput, rc_packet
from .link import VehicleLink
from .websocket import ConnectionClosed, WebSocket, handshake_response

log = logging.getLogger("evader_web_ui")

SEND_PERIOD = 0.02  # 50 Hz, the rate SITL reads RC input at
STATUS_PERIOD = 0.1  # status updates to the pages
CAMERA_MAX_FPS = 20  # cap on frames sent to each viewer
PAGE_DIR = Path(__file__).parent / "page"


@dataclass
class Vehicle:
    """One vehicle's map, input, controller connection, and status link."""

    map: ChannelMap
    input: VehicleInput
    client: WebSocket | None = None
    source: str = "gamepad"
    last_input: float = 0.0
    started: bool = False  # has ever had a live controller
    released: bool = False  # operator let go; hold neutral, do not pause
    error: str | None = None
    sent: int = 0
    link: VehicleLink | None = None


class WorldControl:
    """Pause and resume the Gazebo world through its control service.

    Requests go out one at a time, in the order they were asked for, so a resume
    cannot finish before an earlier pause and leave the world paused. ``paused``
    is the last state Gazebo confirmed. It starts unknown, so the first request
    is always sent (a restarted bridge may find the world already paused).
    """

    def __init__(self, world: str | None) -> None:
        """Name the Gazebo world to pause, or pass None to leave the world alone."""
        self.world = world
        self.paused = False
        self._confirmed = False
        self._lock = asyncio.Lock()

    async def set_paused(self, paused: bool) -> None:
        """Pause or resume the world, skipping a state Gazebo has already confirmed."""
        async with self._lock:
            if self._confirmed and paused == self.paused:
                return
            if self.world is None:
                log.warning("world control disabled; not %s", "pausing" if paused else "resuming")
                self.paused, self._confirmed = paused, True
                return
            if await self._request(paused):
                self.paused, self._confirmed = paused, True
                log.info("world %s", "paused" if paused else "resumed")

    async def _request(self, paused: bool) -> bool:
        """Send one pause or resume to Gazebo; True when it answered yes."""
        cmd = [
            "gz",
            "service",
            "-s",
            f"/world/{self.world}/control",
            "--reqtype",
            "gz.msgs.WorldControl",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "2000",
            "--req",
            f"pause: {'true' if paused else 'false'}",
        ]
        try:
            proc = await asyncio.create_subprocess_exec(
                *cmd, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT
            )
            out, _ = await proc.communicate()
        except FileNotFoundError:
            log.error("cannot %s the world: gz is not installed", "pause" if paused else "resume")
            return False
        if proc.returncode != 0 or b"true" not in out:
            log.error(
                "world %s request failed: %s",
                "pause" if paused else "resume",
                out.decode(errors="replace").strip(),
            )
            return False
        return True


class Bridge:
    """Control pages in, SITL RC packets out, and a paused world on a lost controller."""

    def __init__(
        self,
        maps: list[ChannelMap],
        world: WorldControl,
        timeout: float,
        sitl_host: str = "127.0.0.1",
    ) -> None:
        """Build one vehicle per map and the socket that sends its RC packets."""
        self.vehicles = {m.vehicle: Vehicle(m, VehicleInput(m)) for m in maps}
        self.world = world
        self.timeout = timeout
        self.sitl_host = sitl_host
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.pages: set[WebSocket] = set()
        self.cameras: Cameras | None = None  # created on first camera request

    # --- errors ----------------------------------------------------------
    async def fail(self, v: Vehicle, reason: str) -> None:
        """Record a controller error and pause the world."""
        if v.error is None:
            v.error = reason
            log.error("%s controller error: %s; pausing the simulation", v.map.vehicle, reason)
        await self.world.set_paused(True)

    async def recover(self, v: Vehicle) -> None:
        """Clear this vehicle's error and resume once every vehicle is clear."""
        if v.error is not None:
            log.info("%s controller back; clearing error", v.map.vehicle)
            v.error = None
        # A vehicle with nobody on it must not keep the world paused. Hold it
        # at neutral instead, so the last stick command does not keep running.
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
        """The operator let go of this vehicle. Stop it, and leave the world running."""
        v.input.center()
        v.released = True
        v.error = None
        log.info("%s controller released", v.map.vehicle)
        if not any(x.error for x in self.vehicles.values()):
            await self.world.set_paused(False)

    def prepare_takeover(self, v: Vehicle) -> None:
        """Hand an armed copter to the pilot at mid throttle.

        The mode switch otherwise rests on position 1. On this copter that is
        Circle, and Circle does not fly from the sticks. A Guided (or other
        non-flying) mode is moved to Loiter, which holds the hover. A mode the
        sticks already fly is left where it is. A disarmed copter is left
        alone so the arm gesture still starts from low throttle.
        """
        link = v.link
        if link is None or not link.armed or v.map.mode_set != "copter":
            return
        v.input.axes["left_y"] = 0.0
        # Modes the sticks fly. Anything else (Guided, Circle, Land, …) is
        # handed to Loiter. A mode the sticks already fly is left on its own
        # switch position, so taking control does not change it.
        pilot = {"Stabilize", "AltHold", "Loiter", "PosHold", "Sport", "Acro"}
        want = link.mode if link.mode in pilot else "Loiter"
        if link.slots and want in link.slots:
            index = link.slots.index(want)
            positions = list(v.map.mode_buttons.values())
            if index < len(positions):
                v.input.mode_pwm = positions[index]
                log.info(
                    "%s takeover from %s: %s, throttle centered", v.map.vehicle, link.mode, want
                )
                return
        log.info("%s takeover: throttle centered", v.map.vehicle)

    # --- input from a page -------------------------------------------------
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
        ok = False
        reason = ""
        if action in {"arm", "disarm"}:
            if v.link is None:
                reason = "status link unavailable for this vehicle"
            else:
                ok = await v.link.arm(action == "arm")
                if not ok:
                    reason = "vehicle heartbeat not ready yet"
        elif action == "pause":
            await self.world.set_paused(True)
            ok = True
        elif action == "resume":
            await self.world.set_paused(False)
            ok = True
        else:
            reason = f"unknown control action {action!r}"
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
            # The input clock restarts with the new controller; input from before a
            # release must not count as "no input" the moment it connects.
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

    # --- periodic work -----------------------------------------------------
    async def tick(self, dt: float) -> None:
        """Send each live vehicle's RC packet, and fail one that has gone quiet."""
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

    def _send(self, v: Vehicle) -> None:
        self.udp.sendto(rc_packet(v.input.pwm()), (self.sitl_host, v.map.sitl_rc_port))
        v.sent += 1

    def status(self) -> dict:
        """Pause flag and each vehicle's connection, pulse widths, arm state, and mode."""
        return {
            "type": "status",
            "paused": self.world.paused,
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
        """Send RC on the SITL period and push status to every open page."""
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

    # --- HTTP + WebSocket on one port --------------------------------------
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
        else:
            await self.serve_file(method, path, writer)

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
            self.cameras = Cameras()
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


async def main_async(args: argparse.Namespace) -> None:
    """Load the maps, serve the page, and start each vehicle's status link."""
    maps = [ChannelMap.load(p) for p in args.map]
    bridge = Bridge(
        maps,
        WorldControl(None if args.no_world_control else args.world),
        args.timeout,
        args.sitl_host,
    )
    server = await asyncio.start_server(bridge.handle_connection, args.host, args.port)
    log.info(
        "control page on http://%s:%d/ for %s",
        args.host,
        args.port,
        ", ".join(f"{m.vehicle} -> udp {m.sitl_rc_port}" for m in maps),
    )
    tasks = [server.serve_forever(), bridge.run_loops()]
    for v in bridge.vehicles.values():
        if v.map.mavlink_port and v.map.mode_set:
            v.link = VehicleLink(v.map.mode_set, v.map.sysid or None)
            tasks.append(watch_vehicle(v, args.sitl_host))
    async with server:
        await asyncio.gather(*tasks)


async def watch_vehicle(v: Vehicle, host: str) -> None:
    """Keep a read-only MAVLink connection to one vehicle's second serial port."""
    announced = False
    while True:
        try:
            reader, writer = await asyncio.open_connection(host, v.map.mavlink_port)
        except OSError:
            if not announced:
                log.info(
                    "%s status link not up yet on %s:%d", v.map.vehicle, host, v.map.mavlink_port
                )
                announced = True
            await asyncio.sleep(1.0)
            continue
        announced = False
        log.info("%s status link connected on %s:%d", v.map.vehicle, host, v.map.mavlink_port)
        try:
            await v.link.serve(reader, writer)
        except Exception:
            log.exception("%s status link failed", v.map.vehicle)
        finally:
            v.link.clear_live()
            writer.close()
        await asyncio.sleep(1.0)


def main() -> None:
    """Parse arguments and run the bridge."""
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--map", action="append", required=True, help="vehicle map file (repeat)")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--sitl-host", default="127.0.0.1")
    ap.add_argument("--world", default="air_ground", help="Gazebo world to pause on errors")
    ap.add_argument(
        "--no-world-control",
        action="store_true",
        help="log controller errors without pausing Gazebo",
    )
    ap.add_argument(
        "--timeout", type=float, default=2.0, help="seconds without input before a controller error"
    )
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    asyncio.run(main_async(ap.parse_args()))


if __name__ == "__main__":
    main()
