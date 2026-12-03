"""GCS side of the companion link check: spawn the car at a placement so the rover SITL
gets its JSON sensor feed, then hold the SITL SERIAL0 ports open with heartbeats.

    python3 -m scenarios.link_gcs --case 2m_north
"""
import argparse
import sys
import time

from eval.find_car import PLACEMENTS
from harness import mav
from harness.wait import gz_world_up, tcp_up
from scenarios.find_car import spawn_car, wait_for


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", default="2m_north", choices=[p["id"] for p in PLACEMENTS])
    a = ap.parse_args()
    if not wait_for(lambda: gz_world_up("air_ground"), 300):
        print("link_gcs: Gazebo world did not come up", file=sys.stderr)
        return 2
    print("link_gcs: spawn reply", spawn_car(next(p for p in PLACEMENTS if p["id"] == a.case)) or "<none>", flush=True)
    links = []
    for port in (5760, 5770):  # each SITL boots only once its SERIAL0 is connected
        wait_for(lambda: tcp_up("127.0.0.1", port), 120)
        links.append(mav.connect(f"tcp:127.0.0.1:{port}"))
        print(f"link_gcs: connected {port}", flush=True)
    while True:
        for m in links:
            m.mav.heartbeat_send(6, 8, 0, 0, 0)  # MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID
            while m.recv_match(blocking=False):
                pass
        time.sleep(1)


if __name__ == "__main__":
    sys.exit(main())
