"""Spawn the rover model in Gazebo and hold SITL serial-0 so both autopilots boot.

Spawns the rover in the air_ground world and connects to both SITLs so they boot.
The companion mission flies the quad. Take the sticks: Loiter without landing.
Cancel and land is on the operator page.
The rover's SITL waits for a connection on its MAVLink port before it boots, so
this connects to it first. After that the operator has the rover through the
control page, and this stays connected and logs the rover's own status text
(pre-arm messages and so on). This writes no results and no verdicts; it only logs.
Sim-only: scored procedures use the test runner for the same boot role.

    python3 -m evadersim_py.rover_model_spawner --rover-north 3
"""

from __future__ import annotations

import argparse
import logging
import subprocess
import sys
import time
from collections.abc import Callable
from typing import Any

from evadersim_py import mavlink_connect
from evadersim_py.gz_port_ready import gz_world_up, tcp_up, udp_port_bound
from evadersim_py.gz_rover_spawn import spawn_request

log = logging.getLogger(__name__)


def wait_for(check: Callable[[], bool], timeout: float, what: str) -> None:
    """Call check once a second until it is true, or exit when the wait runs out."""
    end = time.time() + timeout
    while time.time() < end:
        if check():
            return
        time.sleep(1)
    sys.exit(f"timed out waiting for {what}")


def spawn_rover(
    north: float,
    east: float,
    yaw_deg: float,
    world: str,
    *,
    model: str = "evadersim_rover",
) -> None:
    """Create the rover in the Gazebo world at that north, east, and heading."""
    req = spawn_request(model or "evadersim_rover", east, north, yaw_deg)
    out = subprocess.run(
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
    log.info(f"rover spawned at {north} m north, {east} m east, heading {yaw_deg} deg ({out})")


def relay_rover_text(m: Any) -> None:
    """Log the rover's status text until the process stops."""
    while True:
        msg = m.recv_match(type="STATUSTEXT", blocking=True, timeout=5)
        if msg:
            log.info(msg.text)


def main() -> None:
    """Spawn the rover, connect both autopilots, and relay the rover's status text."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--world", default="air_ground")
    ap.add_argument("--rover-north", type=float, default=3.0)
    ap.add_argument("--rover-east", type=float, default=0.0)
    ap.add_argument("--rover-heading", type=float, default=0.0, help="degrees from north")
    ap.add_argument(
        "--rover-model",
        default="evadersim_rover",
        help="Gazebo model:// name (evadersim_rover or evadersim_rover_heavy)",
    )
    ap.add_argument("--quad", default="tcp:127.0.0.1:5760")
    ap.add_argument("--rover", default="tcp:127.0.0.1:5770")
    a = ap.parse_args()
    wait_for(lambda: gz_world_up(a.world), 300, "the Gazebo world")
    # rover-spawn creates the model for every stack; only spawn here if 9012 is missing.
    if udp_port_bound(9012):
        log.info("rover already present (UDP 9012 bound)")
    else:
        spawn_rover(a.rover_north, a.rover_east, a.rover_heading, a.world, model=a.rover_model)
    host, port = a.rover.split(":")[1:]
    wait_for(lambda: tcp_up(host, int(port)), 300, "the rover autopilot")
    rover = mavlink_connect.connect(a.rover)  # the rover's SITL boots once this connects
    log.info("rover autopilot connected")
    host, port = a.quad.split(":")[1:]
    wait_for(lambda: tcp_up(host, int(port)), 300, "the quad autopilot")
    mavlink_connect.connect(a.quad)  # boots the quad's SITL; the companion arms and flies it
    log.info(
        "quad connected; the companion mission flies it. "
        "Take the sticks: Loiter without landing; Cancel and land on the operator page"
    )
    log.info("the rover is yours; arm it with throttle at zero and steering held right")
    relay_rover_text(rover)


if __name__ == "__main__":
    main()
