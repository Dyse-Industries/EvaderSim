"""Resolve which rover the companion is looking at, and the record of what it resolved.

The beacon detector and the rover estimator both call :func:`resolve_rover` with the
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

There is no default model: the field rover has no registry entry yet, so a node without
``rover_model`` refuses to start rather than run on a sim rover's numbers.
"""

from __future__ import annotations

import hashlib
import json
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from evader_py.estimation.car_dynamics import Parameters, car_descriptor
from evader_py.estimation.defaults import rover_platform
from evader_py.estimation.description import rover_geometry_from_urdf

RECORD_VERSION = 1
FROM_REGISTRY = "rover_model"
FROM_PARAMETER = "parameter"
FROM_DESCRIPTION = "description"
DESCRIPTION_PACKAGE = "evader_description"


def description_relpath(model: str) -> str:
    """Path of a rover's URDF inside the ``evader_description`` package share."""
    return f"models/{model}/model.urdf"


@dataclass(frozen=True)
class ResolvedRover:
    """The rover a node runs with: registry values, unless a parameter replaced them."""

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
            "(the field rover has no registry entry yet)"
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
    """The JSON-ready record a node publishes. The rover descriptor rides only with a process step."""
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
