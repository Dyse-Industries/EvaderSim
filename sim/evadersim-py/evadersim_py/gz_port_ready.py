"""Block until a Gazebo world is publishing or a TCP port accepts connections.

python3 -m evadersim_py.gz_port_ready gz --world air_ground
python3 -m evadersim_py.gz_port_ready tcp --port 5760
"""

import argparse
import logging
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

log = logging.getLogger(__name__)


def gz_world_up(world: str) -> bool:
    """True when Gazebo is publishing the world's pose topic."""
    result = subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True, timeout=10)
    topics = result.stdout.split()
    if f"/world/{world}/pose/info" in topics:
        return True
    # One-line breadcrumb when discovery is empty (wrong GZ_PARTITION / USER is typical).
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
    """True when a local UDP socket is bound to ``port`` (IPv4).

    Reads ``/proc/net/udp`` so it works without ``ss`` / iproute2.
    """
    target = f"{port:04X}"
    try:
        lines = Path("/proc/net/udp").read_text().splitlines()
    except OSError:
        return False
    for line in lines[1:]:
        parts = line.split()
        if len(parts) < 2:
            continue
        local = parts[1]  # ip:port in hex
        if local.upper().endswith(f":{target}"):
            return True
    return False


def main() -> int:
    """Wait until a Gazebo world is up or a TCP port accepts connections."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stderr)
    ap = argparse.ArgumentParser()
    ap.add_argument("kind", choices=["gz", "tcp", "udp"])
    ap.add_argument("--world")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int)
    ap.add_argument("--timeout", type=float, default=300)
    a = ap.parse_args()
    end = time.time() + a.timeout
    while time.time() < end:
        if a.kind == "gz" and gz_world_up(a.world):
            return 0
        if a.kind == "tcp" and tcp_up(a.host, a.port):
            return 0
        if a.kind == "udp" and a.port is not None and udp_port_bound(a.port):
            return 0
        time.sleep(1)
    if a.kind == "gz":
        listed = subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True, timeout=10)
        log.error(
            "timeout waiting for gz world %r (GZ_PARTITION=%r USER=%r topics=%d)",
            a.world,
            os.environ.get("GZ_PARTITION", ""),
            os.environ.get("USER", ""),
            len(listed.stdout.split()),
        )
        if listed.stderr.strip():
            log.error("gz topic -l stderr: %s", listed.stderr.strip())
    else:
        log.error(f"timeout waiting for {a.kind} {a.world or a.port}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
