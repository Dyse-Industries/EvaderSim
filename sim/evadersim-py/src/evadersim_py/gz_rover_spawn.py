"""Gazebo world helpers: wait on a condition and spawn the rover and the quad."""

from __future__ import annotations

import math
import os
import subprocess
import time
import xml.etree.ElementTree as ET
from collections.abc import Callable
from pathlib import Path

# evader_description/models, mounted into the Gazebo containers (sim/compose.yaml).
DESCRIPTION_MODELS = Path(os.environ.get("ROVER_DESCRIPTION_MODELS", "/description/models"))
SPAWN_CLEARANCE_M = 0.02  # drop onto the ground from this high
# The quad stands on its legs: leg bottoms are 0.195 m below base_link (quad.urdf.xacro).
QUAD_SPAWN_Z_M = 0.195
QUAD_NAME = "quad"  # Gazebo model name, as truth and the follow camera see it


def rover_urdf(model: str) -> Path:
    """The rover's URDF; Gazebo converts it to SDFormat when it creates the model."""
    return DESCRIPTION_MODELS / model / "model.urdf"


def spawn_height(model: str) -> float:
    """Model-origin height to spawn at. The URDF origin is base_link, base_footprint is the ground."""
    root = ET.parse(rover_urdf(model)).getroot()
    for joint in root.findall("joint"):
        child = joint.find("child")
        if child is not None and child.get("link") == "base_footprint":
            origin = joint.find("origin")
            z = float((origin.get("xyz") if origin is not None else "0 0 0").split()[2])
            return -z + SPAWN_CLEARANCE_M
    raise ValueError(f"{rover_urdf(model)} has no base_footprint joint")


def spawn_request(model: str, east: float, north: float, yaw_deg: float) -> str:
    """EntityFactory text for the rover named "rover" at that east, north and heading."""
    yaw_enu = math.pi / 2 - math.radians(yaw_deg)
    return (
        f'sdf_filename: "{rover_urdf(model)}", name: "rover", pose: {{position: {{x: {east}, '
        f"y: {north}, z: {spawn_height(model)}}}, orientation: {{z: {math.sin(yaw_enu / 2)}, "
        f"w: {math.cos(yaw_enu / 2)}}}}}"
    )


def quad_spawn_request(model: str, east: float, north: float, yaw_deg: float) -> str:
    """EntityFactory text for the quad named "quad" standing at that east, north and heading."""
    yaw_enu = math.pi / 2 - math.radians(yaw_deg)
    return (
        f'sdf_filename: "{rover_urdf(model)}", name: "{QUAD_NAME}", pose: {{position: '
        f"{{x: {east}, y: {north}, z: {QUAD_SPAWN_Z_M}}}, orientation: "
        f"{{z: {math.sin(yaw_enu / 2)}, w: {math.cos(yaw_enu / 2)}}}}}"
    )


def wait_for(pred: Callable[[], bool], timeout: float) -> bool:
    """Poll pred once a second and return whether it became true before timeout."""
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        time.sleep(1)
    return False


def spawn_rover(
    p: dict[str, float | int | str],
    world: str = "air_ground",
    *,
    model: str = "evadersim_rover",
) -> str:
    """Spawn the rover in the named world and return the Gazebo service reply."""
    model_name = str(model or "evadersim_rover")
    req = spawn_request(model_name, float(p["e"]), float(p["n"]), float(p["yaw_deg"]))
    return create(world, req)


def spawn_quad(
    p: dict[str, float | int | str],
    world: str = "air_ground",
    *,
    model: str = "evadersim_quad",
) -> str:
    """Spawn the quad in the named world and return the Gazebo service reply."""
    req = quad_spawn_request(str(model), float(p["e"]), float(p["n"]), float(p["yaw_deg"]))
    return create(world, req)


def create(world: str, req: str) -> str:
    """Call the world's EntityFactory create service and return its reply."""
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
