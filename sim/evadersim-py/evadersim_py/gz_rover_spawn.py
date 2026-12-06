"""Gazebo world helpers: wait on a condition and spawn the rover."""

from __future__ import annotations

import math
import subprocess
import time
from collections.abc import Callable


def wait_for(pred: Callable[[], bool], timeout: float) -> bool:
    """Poll pred once a second and return whether it became true before timeout."""
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        time.sleep(1)
    return False


def spawn_rover(p: dict[str, float | int | str], world: str = "air_ground") -> str:
    """Spawn the rover in the named world and return the Gazebo service reply."""
    yaw_enu = math.pi / 2 - math.radians(float(p["yaw_deg"]))
    req = (
        f'sdf_filename: "model://evadersim_rover", name: "rover", pose: {{position: {{x: {p["e"]}, '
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
