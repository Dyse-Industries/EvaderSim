"""Set up a drive session: park the car, connect both autopilots, then step back.

Spawns the car in the air_ground world and connects to both SITLs so they boot.
The companion flies the quad. Take the sticks: the bridge moves an armed Guided quad to Loiter, and the goal server stops sending.
The car's SITL waits for a connection on its MAVLink port before it boots, so
this connects to it first. After that the operator has the car through the
control page, and this stays connected and logs the car's own status text
(pre-arm messages and so on). This writes no results and no verdicts; it only logs.

    python3 -m evader_sim_py.session --car-north 3
"""

from __future__ import annotations

import argparse
import logging
import math
import subprocess
import sys
import time
from collections.abc import Callable
from typing import Any

from evader_sim_py import mav
from evader_sim_py.wait import gz_world_up, tcp_up

log = logging.getLogger(__name__)


def wait_for(check: Callable[[], bool], timeout: float, what: str) -> None:
    """Call check once a second until it is true, or exit when the wait runs out."""
    end = time.time() + timeout
    while time.time() < end:
        if check():
            return
        time.sleep(1)
    sys.exit(f"session: timed out waiting for {what}")


def spawn_car(north: float, east: float, yaw_deg: float, world: str) -> None:
    """Create the car in the Gazebo world at that north, east, and heading."""
    yaw_enu = math.pi / 2 - math.radians(yaw_deg)
    req = (
        f'sdf_filename: "model://evadersim_car", name: "car", pose: {{position: {{x: {east}, '
        f"y: {north}, z: 0.02}}, orientation: {{z: {math.sin(yaw_enu / 2)}, w: {math.cos(yaw_enu / 2)}}}}}"
    )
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
    log.info(
        f"session: car spawned at {north} m north, {east} m east, heading {yaw_deg} deg ({out})"
    )


def relay_car_text(m: Any) -> None:
    """Log the car's status text for the rest of the session."""
    while True:
        msg = m.recv_match(type="STATUSTEXT", blocking=True, timeout=5)
        if msg:
            log.info(f"session: car says: {msg.text}")


def main() -> None:
    """Spawn the car, connect both autopilots, and relay the car's status text."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--world", default="air_ground")
    ap.add_argument("--car-north", type=float, default=3.0)
    ap.add_argument("--car-east", type=float, default=0.0)
    ap.add_argument("--car-heading", type=float, default=0.0, help="degrees from north")
    ap.add_argument("--quad", default="tcp:127.0.0.1:5760")
    ap.add_argument("--car", default="tcp:127.0.0.1:5770")
    a = ap.parse_args()
    wait_for(lambda: gz_world_up(a.world), 300, "the Gazebo world")
    spawn_car(a.car_north, a.car_east, a.car_heading, a.world)
    host, port = a.car.split(":")[1:]
    wait_for(lambda: tcp_up(host, int(port)), 300, "the car autopilot")
    car = mav.connect(a.car)  # the car's SITL boots once this connects
    log.info("session: car autopilot connected")
    host, port = a.quad.split(":")[1:]
    wait_for(lambda: tcp_up(host, int(port)), 300, "the quad autopilot")
    mav.connect(a.quad)  # boots the quad's SITL; the companion arms and flies it
    log.info(
        "session: quad connected; the companion flies it. "
        "Take the sticks: the bridge moves Guided to Loiter and the goal server stops"
    )
    log.info("session: the car is yours; arm it with throttle at zero and steering held right")
    relay_car_text(car)


if __name__ == "__main__":
    main()
