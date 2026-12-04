"""Set up a drive session: park the car, put the quad overhead, then step back.

Spawns the car in the air_ground world and flies the quad to a hover above the
start point in GUIDED, so its downward camera looks at the car. With
--quad-by companion it only connects to the quad (its SITL boots on that
connection) and leaves arming and flying to the companion's FollowCar goal. The car's SITL
waits for a connection on its MAVLink port before it boots, so this connects to
it first. After that the operator has the car through the control page, and
this stays connected and logs the car's own status text (pre-arm messages and
so on). This writes no results and no verdicts; it only logs.

    python3 -m rc_input.session --car-north 3 --altitude 20
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
import time

from harness import mav
from harness.wait import gz_world_up, tcp_up

COPTER_GUIDED = 4
ARM_WAIT_S = 300
CLIMB_WAIT_S = 120


def wait_for(check, timeout, what):
    end = time.time() + timeout
    while time.time() < end:
        if check():
            return
        time.sleep(1)
    sys.exit(f"session: timed out waiting for {what}")


def spawn_car(north: float, east: float, yaw_deg: float, world: str) -> None:
    yaw_enu = math.pi / 2 - math.radians(yaw_deg)
    req = (f'sdf_filename: "model://evadersim_car", name: "car", pose: {{position: {{x: {east}, '
           f'y: {north}, z: 0.02}}, orientation: {{z: {math.sin(yaw_enu / 2)}, w: {math.cos(yaw_enu / 2)}}}}}')
    out = subprocess.run(["gz", "service", "-s", f"/world/{world}/create", "--reqtype",
                          "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean", "--timeout", "5000",
                          "--req", req], capture_output=True, text=True).stdout.strip()
    print(f"session: car spawned at {north} m north, {east} m east, heading {yaw_deg} deg ({out})")


def hover(url: str, altitude: float) -> None:
    m = mav.connect(url)
    mav.set_interval(m, 33, 500000)   # GLOBAL_POSITION_INT at 2 Hz
    end = time.time() + ARM_WAIT_S
    while True:
        mav.set_mode(m, COPTER_GUIDED)
        if mav.arm(m, True) == 0:
            break
        if time.time() > end:
            sys.exit("session: the quad would not arm in GUIDED")
        time.sleep(2)
    mav.command(m, 22, 0, 0, 0, 0, 0, 0, altitude)   # MAV_CMD_NAV_TAKEOFF
    end = time.time() + CLIMB_WAIT_S
    while time.time() < end:
        pos = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2)
        if pos and pos.relative_alt / 1000.0 > altitude * 0.95:
            print(f"session: quad holding at {pos.relative_alt / 1000.0:.1f} m")
            return
    sys.exit("session: the quad did not reach hover altitude")


def relay_car_text(m) -> None:
    """Log the car's status text for the rest of the session."""
    while True:
        msg = m.recv_match(type="STATUSTEXT", blocking=True, timeout=5)
        if msg:
            print(f"session: car says: {msg.text}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--world", default="air_ground")
    ap.add_argument("--car-north", type=float, default=3.0)
    ap.add_argument("--car-east", type=float, default=0.0)
    ap.add_argument("--car-heading", type=float, default=0.0, help="degrees from north")
    ap.add_argument("--altitude", type=float, default=20.0, help="quad hover height, m")
    ap.add_argument("--quad", default="tcp:127.0.0.1:5760")
    ap.add_argument("--quad-by", choices=("session", "companion"), default="session",
                    help="who flies the quad: this script's fixed hover, or the companion")
    ap.add_argument("--car", default="tcp:127.0.0.1:5770")
    a = ap.parse_args()
    wait_for(lambda: gz_world_up(a.world), 300, "the Gazebo world")
    spawn_car(a.car_north, a.car_east, a.car_heading, a.world)
    host, port = a.car.split(":")[1:]
    wait_for(lambda: tcp_up(host, int(port)), 300, "the car autopilot")
    car = mav.connect(a.car)   # the car's SITL boots once this connects
    print("session: car autopilot connected")
    host, port = a.quad.split(":")[1:]
    wait_for(lambda: tcp_up(host, int(port)), 300, "the quad autopilot")
    if a.quad_by == "session":
        hover(a.quad, a.altitude)
    else:
        mav.connect(a.quad)   # boots the quad's SITL; the companion arms and flies it
        print("session: quad connected; the companion's FollowCar goal flies it")
    print("session: the car is yours; arm it with throttle at zero and steering held right")
    relay_car_text(car)


if __name__ == "__main__":
    main()
