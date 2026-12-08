"""Resolve which car the companion is looking at, and the record of what it resolved.

The beacon detector and the car estimator both call :func:`resolve_rover` with the
``rover_model`` node parameter and, when the ``evader_description`` package is installed,
that rover's URDF. The URDF gives the LED layout and the beacon height
(:func:`rover_geometry_from_urdf`); it is the same file Gazebo spawns and
robot_state_publisher publishes on ``/ugv/robot_description``. Without it the rover
registry (``defaults.rover_platform``) gives them. The registry always gives the rover's
dynamics coefficients, which URDF does not hold. A node parameter that is set explicitly
(``led_layout_m``, ``beacon_height_m``) replaces either, and the record says so.

Each node publishes :func:`resolved_config_record` once, latched, so every bag carries the
configuration the companion actually ran. Bag replay reads that record instead of
rebuilding the configuration from the run's environment.

There is no default model: the field car has no registry entry yet, so a node without
``rover_model`` refuses to start rather than run on a sim car's numbers.
"""

from __future__ import annotations

import hashlib
import json
import re
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from evader_py.estimation.car_dynamics import Parameters, car_descriptor
from evader_py.estimation.defaults import rover_platform

RECORD_VERSION = 1
FROM_REGISTRY = "rover_model"
FROM_PARAMETER = "parameter"
FROM_DESCRIPTION = "description"
DESCRIPTION_PACKAGE = "evader_description"
BEACON_LINK = "base_link"
GROUND_LINK = "base_footprint"
LED_LINK = re.compile(r"led_(\d+)")


def description_relpath(model: str) -> str:
    """Path of a rover's URDF inside the ``evader_description`` package share."""
    return f"models/{model}/model.urdf"


def _fixed_offset(joint: ET.Element) -> np.ndarray:
    """A fixed joint's child position in its parent link; the joint must not rotate it."""
    origin = joint.find("origin")
    xyz = (
        [0.0, 0.0, 0.0]
        if origin is None
        else [float(v) for v in origin.get("xyz", "0 0 0").split()]
    )
    rpy = (
        [0.0, 0.0, 0.0]
        if origin is None
        else [float(v) for v in origin.get("rpy", "0 0 0").split()]
    )
    if any(abs(v) > 1e-12 for v in rpy):
        raise ValueError(f"joint {joint.get('name')} rotates its child; expected a pure offset")
    return np.array(xyz, dtype=np.float64)


def rover_geometry_from_urdf(text: str) -> tuple[np.ndarray, float]:
    """LED layout in ``base_link`` and beacon height from a rover's URDF.

    The LEDs are the links ``led_<i>``, each on a fixed joint from ``base_link``; ``i`` is the
    LED index. ``base_link`` is the beacon frame and ``base_footprint`` (fixed, straight
    below it) is the ground, so the beacon height is the distance between them. Raises
    ``ValueError`` when the URDF does not have that shape.
    """
    root = ET.fromstring(text)
    leds: dict[int, np.ndarray] = {}
    height = None
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        child_link = child.get("link") or ""
        match = LED_LINK.fullmatch(child_link)
        if not match and child_link != GROUND_LINK:
            continue
        if parent.get("link") != BEACON_LINK or joint.get("type") != "fixed":
            raise ValueError(f"{child_link} must hang on a fixed joint from {BEACON_LINK}")
        offset = _fixed_offset(joint)
        if match:
            leds[int(match.group(1))] = offset
        else:
            if abs(offset[0]) > 1e-12 or abs(offset[1]) > 1e-12 or offset[2] >= 0.0:
                raise ValueError(f"{GROUND_LINK} must be straight below {BEACON_LINK}")
            height = float(-offset[2])
    if height is None:
        raise ValueError(f"URDF has no {GROUND_LINK} under {BEACON_LINK}")
    if sorted(leds) != list(range(len(leds))) or len(leds) < 3:
        raise ValueError(f"LED links must be led_0 .. led_<n-1> with n >= 3; found {sorted(leds)}")
    return np.array([leds[i] for i in range(len(leds))], dtype=np.float64), height


@dataclass(frozen=True)
class ResolvedRover:
    """The car a node runs with: registry values, unless a parameter replaced them."""

    model: str
    led_layout_body: np.ndarray
    beacon_height_m: float
    parameters: Parameters
    layout_source: str
    beacon_height_source: str
    description_sha256: str | None = None


def resolve_rover(
    model: str | None,
    *,
    description: str | None = None,
    led_layout_m: Sequence[float] | None = None,
    beacon_height_m: float | None = None,
) -> ResolvedRover:
    """Look up ``model``, read its description if given, and apply any explicit overrides.

    ``description`` is the URDF text of ``model``; ``None`` means "take the geometry
    from the registry". ``led_layout_m`` is the flattened (n, 3) layout as a ROS double array; ``None`` or an
    empty sequence means "take it from the registry". Raises ``ValueError`` when the model
    is missing or unknown, or the layout is not a whole number of points.
    """
    if model is None or str(model).strip() == "":
        raise ValueError(
            "rover_model is not set; set it to a rover registry name "
            "(the field car has no registry entry yet)"
        )
    try:
        platform = rover_platform(str(model))
    except KeyError as exc:
        raise ValueError(str(exc.args[0]) if exc.args else str(exc)) from exc

    layout = platform.led_layout_body
    layout_source = FROM_REGISTRY
    height = platform.beacon_height_m
    height_source = FROM_REGISTRY
    description_sha256 = None
    if description is not None:
        layout, height = rover_geometry_from_urdf(description)
        layout_source = height_source = FROM_DESCRIPTION
        description_sha256 = hashlib.sha256(description.encode()).hexdigest()
    if led_layout_m is not None and len(led_layout_m) > 0:
        flat = np.asarray(list(led_layout_m), dtype=np.float64)
        if flat.size % 3 != 0:
            raise ValueError(f"led_layout_m has {flat.size} values; expected x, y, z per LED")
        layout = flat.reshape(-1, 3)
        layout_source = FROM_PARAMETER

    if beacon_height_m is not None:
        height = float(beacon_height_m)
        height_source = FROM_PARAMETER

    return ResolvedRover(
        model=platform.model,
        led_layout_body=np.array(layout, dtype=np.float64),
        beacon_height_m=float(height),
        parameters=platform.parameters(),
        layout_source=layout_source,
        beacon_height_source=height_source,
        description_sha256=description_sha256,
    )


def resolved_config_record(
    rover: ResolvedRover, *, node: str, process_dt_s: float | None = None
) -> dict:
    """The JSON-ready record a node publishes. The car descriptor rides only with a process step."""
    record: dict = {
        "version": RECORD_VERSION,
        "node": node,
        "rover_model": rover.model,
        "led_layout_body_m": rover.led_layout_body.tolist(),
        "beacon_height_m": rover.beacon_height_m,
        "sources": {
            "led_layout_body_m": rover.layout_source,
            "beacon_height_m": rover.beacon_height_source,
        },
    }
    if rover.description_sha256 is not None:
        record["description_sha256"] = rover.description_sha256
    if process_dt_s is not None:
        record["car"] = car_descriptor(rover.parameters, dt_s=float(process_dt_s))
    return record


def encode_record(record: dict) -> str:
    """Stable JSON text for a ``std_msgs/String`` payload."""
    return json.dumps(record, sort_keys=True)
