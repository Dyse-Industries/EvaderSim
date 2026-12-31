"""Gazebo world controls for the sim stack: play, pause, and step.

Runs on the Gazebo image (no ROS). The companion operator bridge publishes
commands over UDP (shared network namespace) and optionally on
``/sim/gz_controls/cmd``.

    python3 -m evadersim_py.gz_controls --world air_ground --port 8091
"""

from __future__ import annotations

import argparse
import json
import logging
import socket
import sys
import time
from typing import Any

log = logging.getLogger(__name__)


def world_control(
    node: Any, world: str, *, pause: bool | None = None, step: bool = False, timeout_ms: int = 2000
) -> bool:
    """Call Gazebo ``/world/<name>/control`` on a persistent transport node."""
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.world_control_pb2 import WorldControl

    req = WorldControl()
    if pause is not None:
        req.pause = pause
    if step:
        req.step = True
    if pause is None and not step:
        return False
    ok, rep = node.request(f"/world/{world}/control", req, WorldControl, Boolean, timeout_ms)
    succeeded = bool(ok and getattr(rep, "data", False))
    if not succeeded:
        log.error("world control failed (pause=%s step=%s)", pause, step)
    return succeeded


def apply_command(node: Any, world: str, command: str) -> bool:
    """Apply one play/pause/step command string."""
    cmd = command.strip().lower()
    if cmd == "pause":
        return world_control(node, world, pause=True)
    if cmd in {"play", "resume"}:
        return world_control(node, world, pause=False)
    if cmd == "step":
        return world_control(node, world, step=True)
    log.warning("unknown gz command %r", command)
    return False


_LIGHTING_PRESETS: dict[str, tuple[float, float]] = {
    "cave": (0.03, 0.1),
    "normal": (0.8, 1.0),
    "ultra-bright": (1.8, 3.0),
}


def apply_lighting(
    node: Any,
    world: str,
    preset: str,
    *,
    attempts: int = 5,
    retry_delay_s: float = 1.0,
    timeout_ms: int = 2000,
) -> bool:
    """Set the ``sun`` directional light intensity and diffuse level."""
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.light_pb2 import Light

    rgb, intensity = _LIGHTING_PRESETS[preset]
    req = Light()
    req.name = "sun"
    req.type = Light.DIRECTIONAL
    req.diffuse.r = rgb
    req.diffuse.g = rgb
    req.diffuse.b = rgb
    req.diffuse.a = 1.0
    req.specular.r = rgb
    req.specular.g = rgb
    req.specular.b = rgb
    req.specular.a = 1.0
    req.intensity = intensity
    for attempt in range(1, max(1, attempts) + 1):
        ok, rep = node.request(f"/world/{world}/light_config", req, Light, Boolean, timeout_ms)
        if bool(ok and getattr(rep, "data", False)):
            log.info("lighting %s -> ok", preset)
            return True
        if attempt < attempts:
            time.sleep(retry_delay_s)
    log.error("lighting %s -> fail after %d attempts", preset, max(1, attempts))
    return False


def main(argv: list[str] | None = None) -> None:
    r"""Listen for UDP JSON ``{"command": "pause|play|step"}`` and drive Gazebo."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--world", default="air_ground")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8091)
    ap.add_argument("--lighting", choices=("cave", "normal", "ultra-bright"), default=None)
    args = ap.parse_args(argv)

    from gz.transport13 import Node

    node = Node()
    if args.lighting and not apply_lighting(node, args.world, args.lighting):
        sys.exit(1)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.host, args.port))
    log.info("listening on udp %s:%d for world %s", args.host, args.port, args.world)
    while True:
        data, addr = sock.recvfrom(4096)
        try:
            payload = json.loads(data.decode())
            command = payload.get("command", "")
        except (UnicodeDecodeError, json.JSONDecodeError, AttributeError):
            command = data.decode(errors="replace").strip()
        ok = apply_command(node, args.world, command)
        log.info("%s from %s -> %s", command, addr, "ok" if ok else "fail")


if __name__ == "__main__":
    main()
