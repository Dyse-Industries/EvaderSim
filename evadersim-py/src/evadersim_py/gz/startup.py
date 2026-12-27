"""Gazebo world readiness, vehicle spawning, and SITL serial-0 boot/hold."""

from __future__ import annotations

import argparse
import logging
import math
import os
import socket
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from evadersim_py.paths import (
    CONTAINER_ASSETS,
    CONTAINER_RESULTS,
    GZ_WORLD_FILE,
    GZ_WORLD_NAME,
    RUN_ID,
    assets_dir,
    run_directory,
)

log = logging.getLogger(__name__)

DESCRIPTION_MODELS = Path(
    os.environ.get("ROVER_DESCRIPTION_MODELS", "/opt/evader/share/evader_description/models")
)
SPAWN_CLEARANCE_M = 0.02
# The quad stands on its legs: leg bottoms are 0.195 m below base_link (quad.urdf.xacro).
QUAD_SPAWN_Z_M = 0.195
QUAD_NAME = "quad"


def world_from_env() -> tuple[str, str]:
    """``EVADER_GZ_WORLD_NAME`` and ``EVADER_GZ_WORLD_FILE``. Compose sets both."""
    name = os.environ.get(GZ_WORLD_NAME, "").strip()
    path = os.environ.get(GZ_WORLD_FILE, "").strip()
    if not name or not path:
        raise SystemExit(f"{GZ_WORLD_NAME} and {GZ_WORLD_FILE} are required")
    return name, path


def gz_world_up(world: str) -> bool:
    """True when Gazebo is publishing the world's pose topic."""
    result = subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True, timeout=10)
    topics = result.stdout.split()
    if f"/world/{world}/pose/info" in topics:
        return True
    if result.returncode != 0 or not topics:
        err = (result.stderr or "").strip().replace("\n", " ")
        log.debug(
            "gz topic -l empty/fail rc=%s partition=%s user=%s stderr=%s",
            result.returncode,
            os.environ.get("GZ_PARTITION", ""),
            os.environ.get("USER", ""),
            err or "<none>",
        )
    return False


def tcp_up(host: str, port: int) -> bool:
    """True when a TCP connection to the host and port succeeds."""
    try:
        with socket.create_connection((host, port), timeout=1):
            return True
    except OSError:
        return False


def udp_port_bound(port: int) -> bool:
    """True when a local UDP socket is bound to ``port`` (IPv4)."""
    target = f"{port:04X}"
    try:
        lines = Path("/proc/net/udp").read_text().splitlines()
    except OSError:
        return False
    for line in lines[1:]:
        parts = line.split()
        if len(parts) >= 2 and parts[1].upper().endswith(f":{target}"):
            return True
    return False


def tcp_port_bound(port: int) -> bool:
    """True when a local TCP socket is listening on ``port`` (IPv4) without connecting."""
    target = f"{port:04X}"
    try:
        lines = Path("/proc/net/tcp").read_text().splitlines()
    except OSError:
        return False
    for line in lines[1:]:
        parts = line.split()
        if len(parts) >= 4 and parts[1].upper().endswith(f":{target}") and parts[3] == "0A":
            return True
    return False


def wait_for(pred: Callable[[], bool], timeout: float) -> bool:
    """Poll ``pred`` once a second and return whether it became true before timeout."""
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        time.sleep(1)
    return False


def rover_urdf(model: str) -> Path:
    """Return the URDF path for ``model`` under ``DESCRIPTION_MODELS``."""
    return DESCRIPTION_MODELS / model / "model.urdf"


def spawn_height(model: str) -> float:
    """Model-origin height to spawn at (base_footprint to base_link + clearance)."""
    root = ET.parse(rover_urdf(model)).getroot()
    for joint in root.findall("joint"):
        child = joint.find("child")
        if child is not None and child.get("link") == "base_footprint":
            origin = joint.find("origin")
            z = float((origin.get("xyz") if origin is not None else "0 0 0").split()[2])
            return -z + SPAWN_CLEARANCE_M
    raise ValueError(f"{rover_urdf(model)} has no base_footprint joint")


@dataclass(frozen=True)
class Vehicle:
    """How to spawn one model from compose's environment."""

    env: str
    default_model: str
    default_north: str
    gz_name: str
    udp_port: int
    z_m: float | None = None  # None: height from the URDF base_footprint joint


VEHICLES = {
    "quad": Vehicle("EVADER_GZ_QUAD", "evadersim_quad", "0", "quad", 9002, QUAD_SPAWN_Z_M),
    "rover": Vehicle("EVADER_GZ_ROVER", "evadersim_rover", "3", "rover", 9012),
}


def entity_request(
    model: str, gz_name: str, east: float, north: float, z: float, yaw_deg: float
) -> str:
    """EntityFactory text for ``gz_name`` at that east, north, height, and heading."""
    yaw_enu = math.pi / 2 - math.radians(yaw_deg)
    return (
        f'sdf_filename: "{rover_urdf(model)}", name: "{gz_name}", pose: {{position: '
        f"{{x: {east}, y: {north}, z: {z}}}, orientation: "
        f"{{z: {math.sin(yaw_enu / 2)}, w: {math.cos(yaw_enu / 2)}}}}}"
    )


def create(world: str, req: str) -> str:
    """Call the world's EntityFactory create service and return its reply."""
    return subprocess.run(
        [
            "gz",
            "service",
            "-s",
            f"/world/{world}/create",
            "--reqtype",
            "gz.msgs.EntityFactory",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "5000",
            "--req",
            req,
        ],
        capture_output=True,
        text=True,
    ).stdout.strip()


def spawn(vehicle: str) -> str:
    """Create the named vehicle from ``EVADER_GZ_WORLD_NAME`` and ``<ENV>_{MODEL,NORTH,EAST,HEADING}``."""
    spec = VEHICLES[vehicle]
    model = os.environ.get(f"{spec.env}_MODEL", spec.default_model)
    pose = {
        "e": float(os.environ.get(f"{spec.env}_EAST", "0")),
        "n": float(os.environ.get(f"{spec.env}_NORTH", spec.default_north)),
        "yaw": float(os.environ.get(f"{spec.env}_HEADING", "0")),
    }
    z = spec.z_m if spec.z_m is not None else spawn_height(model)
    world_name, _world_file = world_from_env()
    return create(
        world_name,
        entity_request(model, spec.gz_name, pose["e"], pose["n"], z, pose["yaw"]),
    )


def adversary_sdf() -> Path:
    """Return the non-physical adversary SDF path in container or host package assets."""
    container_path = Path(CONTAINER_ASSETS) / "models" / "adversary" / "model.sdf"
    return (
        container_path
        if container_path.is_file()
        else assets_dir() / "models" / "adversary" / "model.sdf"
    )


def spawn_adversaries(world_name: str, specs: Sequence[dict[str, Any]]) -> list[str]:
    """Spawn every configured kinematic adversary in ``world_name``."""
    out: list[str] = []
    for s in specs:
        yaw = math.pi / 2 - math.radians(float(s.get("yaw_deg", 0.0)))
        req = (
            f'sdf_filename: "{adversary_sdf()}", name: "{s["name"]}", pose: {{position: '
            f"{{x: {float(s.get('e', -4.0))}, y: {float(s.get('n', -5.0))}, z: 0.0}}, orientation: "
            f"{{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}}}"
        )
        out.append(create(world_name, req))
    return out


def mavlink_connect(url: str, source_system: int = 255, timeout: float = 120) -> Any:
    """Open a MAVLink connection and wait for a heartbeat."""
    from pymavlink import mavutil

    m = mavutil.mavlink_connection(url, source_system=source_system)
    m.wait_heartbeat(timeout=timeout)
    return m


class Ports:
    """Hold both SITL serial-0 links open so the vehicles boot into the companion."""

    def __init__(self, copter: Any, rover: Any) -> None:
        """Start heartbeats on both serial-0 links."""
        self.copter, self.rover = copter, rover
        self.running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while self.running:
            try:
                self.copter.mav.heartbeat_send(6, 8, 0, 0, 0)
                self.rover.mav.heartbeat_send(6, 8, 0, 0, 0)
                while self.copter.recv_match(blocking=False):
                    pass
                while self.rover.recv_match(blocking=False):
                    pass
            except OSError:
                if not self.running:
                    return
                raise
            time.sleep(1.0)

    def close(self) -> None:
        """Stop heartbeats, join the pump thread, then close both links."""
        self.running = False
        self._thread.join(timeout=2.0)
        self.copter.close()
        self.rover.close()


def boot(world: str) -> Ports | None:
    """Wait for the world, ensure the rover (and 9012) exist, and hold serial 0."""
    from pymavlink import mavutil

    if not wait_for(lambda: gz_world_up(world), 300):
        log.error("Gazebo world did not come up")
        return None
    if not wait_for(lambda: udp_port_bound(9012), 120):
        log.error("rover ArduPilotPlugin port 9012 not bound")
        return None
    if not wait_for(lambda: tcp_port_bound(5770), 120):
        log.error("rover SERIAL0 port 5770 not bound")
        return None
    if not wait_for(lambda: tcp_port_bound(5760), 120):
        log.error("copter SERIAL0 port 5760 not bound")
        return None
    # Open both SERIAL0 TCP links before waiting for heartbeats: SITL's default
    # tcp:0:wait blocks in accept(), and Gazebo locksteps both vehicles, so waiting
    # on one heartbeat before connecting the other deadlocks Gazebo for the timeout.
    rover = mavutil.mavlink_connection("tcp:127.0.0.1:5770", source_system=255)
    copter = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
    if rover.wait_heartbeat(timeout=120) is None:
        log.error("timed out waiting for rover heartbeat")
        rover.close()
        copter.close()
        return None
    if copter.wait_heartbeat(timeout=120) is None:
        log.error("timed out waiting for copter heartbeat")
        rover.close()
        copter.close()
        return None
    log.info("serial 0 open on both vehicles")
    return Ports(copter, rover)


def _cmd_wait(a: argparse.Namespace) -> int:
    def check() -> bool:
        if a.kind == "gz":
            return gz_world_up(a.world)
        if a.kind == "gz-ready":
            return gz_world_up(a.world) and udp_port_bound(9002) and udp_port_bound(9012)
        if a.kind == "stack":
            # stack.ready is written only after both serial-0 links are held.
            try:
                run = run_directory(CONTAINER_RESULTS, os.environ.get(RUN_ID, "").strip())
            except ValueError:
                return False
            return (run / "stack.ready").is_file() and gz_world_up(a.world)
        if a.kind == "tcp":
            return tcp_up(a.host, a.port)
        return a.port is not None and udp_port_bound(a.port)

    if wait_for(check, a.timeout):
        return 0
    log.error("timeout waiting for %s %s", a.kind, a.world or a.port)
    return 1


def _cmd_spawn(a: argparse.Namespace) -> int:
    spec = VEHICLES[a.vehicle]
    log.info("%s", spawn(a.vehicle) or "<no gz reply>")
    if wait_for(lambda: udp_port_bound(spec.udp_port), 60):
        return 0
    log.error("%s ArduPilotPlugin port %s not bound", a.vehicle, spec.udp_port)
    return 1


def _cmd_serve(a: argparse.Namespace) -> int:
    import signal

    proc = subprocess.Popen(["gz", "sim", "-s", "-r", "-v1", "--headless-rendering", a.world_file])

    def _forward(signum: int, _frame: Any) -> None:
        proc.send_signal(signum)

    signal.signal(signal.SIGINT, _forward)
    signal.signal(signal.SIGTERM, _forward)

    if not wait_for(lambda: gz_world_up(a.world), 90):
        proc.terminate()
        return 1
    for vehicle in ("quad", "rover"):
        log.info("%s", spawn(vehicle) or f"<{vehicle}: no gz reply>")
    return proc.wait()


def _cmd_hold_serial0(a: argparse.Namespace) -> int:
    if not wait_for(lambda: gz_world_up(a.world), 300):
        sys.exit("timed out waiting for the Gazebo world")
    if not wait_for(lambda: udp_port_bound(9012), 120):
        sys.exit("rover ArduPilotPlugin port 9012 not bound")
    r_host, r_port = a.rover.split(":")[1:]
    if not wait_for(lambda: tcp_up(r_host, int(r_port)), 300):
        sys.exit("timed out waiting for the rover autopilot")
    rover = mavlink_connect(a.rover)
    log.info("rover autopilot connected")
    q_host, q_port = a.quad.split(":")[1:]
    if not wait_for(lambda: tcp_up(q_host, int(q_port)), 300):
        sys.exit("timed out waiting for the quad autopilot")
    mavlink_connect(a.quad)
    log.info(
        "quad connected; the companion mission flies it. Take the sticks: Loiter without landing"
    )
    while True:
        msg = rover.recv_match(type="STATUSTEXT", blocking=True, timeout=5)
        if msg:
            log.info(msg.text)


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for ``wait`` and ``hold-serial0``."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    ap = argparse.ArgumentParser(prog="evadersim_py.gz_boot")
    sub = ap.add_subparsers(dest="cmd", required=True)

    w = sub.add_parser("wait")
    w.set_defaults(func=_cmd_wait)
    w.add_argument("kind", choices=["gz", "gz-ready", "stack", "tcp", "udp"])
    w.add_argument("--world", default=os.environ.get(GZ_WORLD_NAME, ""))
    w.add_argument("--host", default="127.0.0.1")
    w.add_argument("--port", type=int)
    w.add_argument("--timeout", type=float, default=300)

    s = sub.add_parser("serve")
    s.set_defaults(func=_cmd_serve)
    s.add_argument("--world", default=os.environ.get(GZ_WORLD_NAME, ""))
    s.add_argument("--world-file", default=os.environ.get(GZ_WORLD_FILE, ""))

    h = sub.add_parser("hold-serial0")
    h.set_defaults(func=_cmd_hold_serial0)
    h.add_argument("--world", default=os.environ.get(GZ_WORLD_NAME, ""))
    h.add_argument("--quad", default="tcp:127.0.0.1:5760")
    h.add_argument("--rover", default="tcp:127.0.0.1:5770")

    s = sub.add_parser("spawn")
    s.add_argument("vehicle", choices=tuple(VEHICLES))
    s.set_defaults(func=_cmd_spawn)

    args = ap.parse_args(argv)
    name, path = world_from_env()
    if hasattr(args, "world") and not str(args.world).strip():
        args.world = name
    if hasattr(args, "world_file") and not str(args.world_file).strip():
        args.world_file = path
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
