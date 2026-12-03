"""Gazebo world helpers shared by the scenarios: wait on a condition, spawn the car,
read the latest sim time from the truth record."""
import math
import subprocess
import time

from harness.awake import AwakeClock
from harness.record import load


def wait_for(pred, timeout):
    clock = AwakeClock()
    while clock.elapsed() < timeout:
        if pred():
            return True
        time.sleep(1)
    return False


def spawn_car(p):
    yaw_enu = math.pi / 2 - math.radians(p["yaw_deg"])
    req = (f'sdf_filename: "model://evadersim_car", name: "car", pose: {{position: {{x: {p["e"]}, '
           f'y: {p["n"]}, z: 0.02}}, orientation: {{z: {math.sin(yaw_enu / 2)}, w: {math.cos(yaw_enu / 2)}}}}}')
    return subprocess.run(["gz", "service", "-s", "/world/air_ground/create", "--reqtype",
                           "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean", "--timeout", "5000",
                           "--req", req], capture_output=True, text=True).stdout.strip()


def last_sim_time(path):
    rows = load(path)
    return rows[-1]["sim_time"] if rows else None
