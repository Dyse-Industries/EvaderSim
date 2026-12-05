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
import subprocess
import sys

log = logging.getLogger(__name__)


def world_control(world: str, *, pause: bool | None = None, step: bool = False) -> bool:
    """Call Gazebo ``/world/<name>/control``. True when Gazebo answered yes."""
    parts: list[str] = []
    if pause is not None:
        parts.append(f"pause: {'true' if pause else 'false'}")
    if step:
        parts.append("step: true")
    if not parts:
        return False
    req = ", ".join(parts)
    try:
        proc = subprocess.run(
            [
                "gz",
                "service",
                "-s",
                f"/world/{world}/control",
                "--reqtype",
                "gz.msgs.WorldControl",
                "--reptype",
                "gz.msgs.Boolean",
                "--timeout",
                "2000",
                "--req",
                req,
            ],
            capture_output=True,
            text=True,
            check=False,
        )
    except FileNotFoundError:
        log.error("gz is not installed")
        return False
    ok = proc.returncode == 0 and "true" in (proc.stdout or "").lower()
    if not ok:
        log.error(
            "world control failed (%s): %s",
            req,
            (proc.stdout or proc.stderr or "").strip(),
        )
    return ok


def apply_command(world: str, command: str) -> bool:
    """Apply one play/pause/step command string."""
    cmd = command.strip().lower()
    if cmd == "pause":
        return world_control(world, pause=True)
    if cmd in {"play", "resume"}:
        return world_control(world, pause=False)
    if cmd == "step":
        return world_control(world, step=True)
    log.warning("unknown gz command %r", command)
    return False


def main(argv: list[str] | None = None) -> None:
    r"""Listen for UDP JSON ``{"command": "pause|play|step"}`` and drive Gazebo."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--world", default="air_ground")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8091)
    args = ap.parse_args(argv)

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
        ok = apply_command(args.world, command)
        log.info("%s from %s -> %s", command, addr, "ok" if ok else "fail")


if __name__ == "__main__":
    main()
