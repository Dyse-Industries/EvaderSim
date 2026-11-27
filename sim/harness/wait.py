"""Block until a Gazebo world is publishing or a TCP port accepts connections.

    python3 -m harness.wait gz --world air_ground
    python3 -m harness.wait tcp --port 5760
"""
import argparse
import socket
import subprocess
import sys
import time


def gz_world_up(world):
    out = subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True, timeout=10).stdout
    return f"/world/{world}/pose/info" in out.split()


def tcp_up(host, port):
    try:
        with socket.create_connection((host, port), timeout=1):
            return True
    except OSError:
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("kind", choices=["gz", "tcp"])
    ap.add_argument("--world")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int)
    ap.add_argument("--timeout", type=float, default=300)
    a = ap.parse_args()
    end = time.time() + a.timeout
    while time.time() < end:
        if (a.kind == "gz" and gz_world_up(a.world)) or (a.kind == "tcp" and tcp_up(a.host, a.port)):
            return 0
        time.sleep(1)
    print(f"timeout waiting for {a.kind} {a.world or a.port}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
