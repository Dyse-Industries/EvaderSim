"""Gazebo world helpers: wait on a condition and spawn the car."""

from __future__ import annotations

import math
import subprocess
import time
from collections.abc import Callable

from evader_sim_py.awake import AwakeClock


def wait_for(pred: Callable[[], bool], timeout: float) -> bool:
    """Poll pred once a second and return whether it became true before the awake timeout."""
    clock = AwakeClock()
    while clock.elapsed() < timeout:
        if pred():
            return True
        time.sleep(1)
    return False


def spawn_car(p: dict[str, float | int | str], world: str = "air_ground") -> str:
    """Spawn the car in the named world and return the Gazebo service reply."""
    yaw_enu = math.pi / 2 - math.radians(float(p["yaw_deg"]))
    req = (
        f'sdf_filename: "model://evadersim_car", name: "car", pose: {{position: {{x: {p["e"]}, '
        f"y: {p['n']}, z: 0.02}}, orientation: {{z: {math.sin(yaw_enu / 2)}, w: {math.cos(yaw_enu / 2)}}}}}"
    )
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
