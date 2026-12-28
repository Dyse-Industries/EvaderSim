#!/usr/bin/env python
"""Declared sim camera mounts and beacon layouts.

Nothing here is measured. The sim files mark the body and LED poses as
placeholders.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from evader_py.geom.pinhole_frames import CameraGeometry

# Sim LED link poses (led_<i>) in the rover URDF's base_link. The URDF marks the
# chassis, wheel, and mass values as placeholders. These coordinates are the
# same kind of stand-in: they are not a measured CG-frame layout.
# 4-LED dual triangle (Mr Scott, 2026-12-03): two triangles share an edge.
# Row 0 = right-angle vertex on the shared edge, 1 = other shared-edge end,
# 2 = equilateral apex (forward), 3 = right-triangle third (rearward). Shared
# edge length 0.20 m. The detector solves one triangle and checks the pose
# against the rest. Expected to be replaced by the layout optimization.
# Change ros/src/evader_description/urdf/evadersim_rover.urdf.xacro with it
# (tests/test_rover_description.py checks they agree).
SIM_LED_TRIANGLES = ((0, 1, 3), (0, 1, 2))  # right triangle, equilateral
SIM_LED_SOURCE = (
    "ros/src/evader_description/models/evadersim_rover/model.urdf led_<i> link poses in base_link "
    "(4-LED shared-edge right + equilateral); "
    "the file marks the model as a placeholder, and base_link is not a measured center of gravity"
)

# The 4-LED layout camera-localization-sizing.md was written for. Its figures
# are checked against this layout, not the one on the rover.
SIZING_NOTE_LAYOUT_BODY = np.array(
    [
        [0.18, 0.0, 0.12],
        [-0.15, 0.10, 0.12],
        [-0.15, -0.10, 0.12],
        [-0.03, 0.0, 0.12],
    ],
    dtype=float,
)

# Layout-plan baseline. The plan gives the leg lengths and not the origin.
TRIANGLE_LAYOUT_BODY = np.array(
    [
        [0.00, 0.00, 0.0],
        [0.40, 0.00, 0.0],
        [0.00, 0.20, 0.0],
    ]
)
TRIANGLE_LAYOUT_SOURCE = (
    "3-LED layout-plan baseline, legs 0.40 m and 0.20 m; "
    "the right angle is placed at the body origin"
)


_ROVER_SDF = "ros/src/evader_description/models/evadersim_rover/model.urdf"
_HEAVY_ROVER_SDF = "ros/src/evader_description/models/evadersim_rover_heavy/model.urdf"
DEFAULT_ROVER_MODEL = "evadersim_rover"
HEAVY_ROVER_MODEL = "evadersim_rover_heavy"

SIM_LED_LAYOUT_BODY = np.array(
    [
        [0.02, -0.10, 0.12],
        [0.02, 0.10, 0.12],
        [0.19320508075688772, 0.0, 0.12],
        [-0.18, -0.10, 0.12],
    ],
    dtype=float,
)
_NOMINAL_HEIGHT = 0.13

HEAVY_LED_LAYOUT_BODY = np.array(
    [
        [0.03, -0.15, 0.12],
        [0.03, 0.15, 0.12],
        [0.28980762113533154, 0.0, 0.12],
        [-0.27, -0.15, 0.12],
    ],
    dtype=float,
)
_HEAVY_HEIGHT = 0.14
SIM_LED_RADIUS_M = 0.035

HEAVY_LED_SOURCE = (
    f"{_HEAVY_ROVER_SDF} led_<i> link poses in base_link "
    "(4-LED shared-edge right + equilateral, 0.30 m shared edge); "
    "synthetic heavier platform, not measured"
)


@dataclass(frozen=True)
class RoverPlatform:
    """Declared LED layout and beacon height for one Gazebo rover model name."""

    model: str
    sdf_relpath: str
    led_layout_body: np.ndarray
    beacon_height_m: float


def _copied(values: np.ndarray) -> Callable[[], np.ndarray]:
    """A default factory that returns a fresh copy of ``values``."""
    source = np.array(values, dtype=float, copy=True)

    def copy() -> np.ndarray:
        return np.array(source, dtype=float, copy=True)

    return copy


_ROVER_PLATFORMS: dict[str, RoverPlatform] = {
    DEFAULT_ROVER_MODEL: RoverPlatform(
        model=DEFAULT_ROVER_MODEL,
        sdf_relpath=_ROVER_SDF,
        led_layout_body=SIM_LED_LAYOUT_BODY,
        beacon_height_m=_NOMINAL_HEIGHT,
    ),
    HEAVY_ROVER_MODEL: RoverPlatform(
        model=HEAVY_ROVER_MODEL,
        sdf_relpath=_HEAVY_ROVER_SDF,
        led_layout_body=HEAVY_LED_LAYOUT_BODY,
        beacon_height_m=_HEAVY_HEIGHT,
    ),
}


def rover_platform(model: str | None = None) -> RoverPlatform:
    """Return the declared platform for ``model`` (default: nominal ``evadersim_rover``)."""
    key = DEFAULT_ROVER_MODEL if model is None or model == "" else str(model)
    if key not in _ROVER_PLATFORMS:
        raise KeyError(f"unknown rover model {key!r}; known={sorted(_ROVER_PLATFORMS)}")
    return _ROVER_PLATFORMS[key]


_BORE = CameraGeometry(
    name="bore",
    width=1280,
    height=800,
    theta_h_rad=1.0471976,
    f_px=1108.512454375729,
    cx=640.0,
    cy=400.0,
    position_body_m=np.array([0.0, 0.0, -0.05], dtype=float),
    rotation_body_from_optical=np.array(
        [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=float
    ),
    source="evadersim_quad downcam",
    status="placeholder",
)
_FORWARD_IR = CameraGeometry(
    name="forward_ir",
    width=640,
    height=400,
    theta_h_rad=1.0471976,
    f_px=554.2562271878645,
    cx=320.0,
    cy=200.0,
    position_body_m=np.array([0.12, -0.03, 0.0], dtype=float),
    rotation_body_from_optical=np.array(
        [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]], dtype=float
    ),
    source="evadersim_quad fwdcam_ir",
    status="placeholder",
)


@dataclass(frozen=True)
class BoreCamera(CameraGeometry):
    """Declared bore camera: 1280×800, 60° horizontal field, sim mount."""

    name: str = _BORE.name
    width: int = _BORE.width
    height: int = _BORE.height
    theta_h_rad: float = _BORE.theta_h_rad
    f_px: float = _BORE.f_px
    cx: float = _BORE.cx
    cy: float = _BORE.cy
    dist: np.ndarray | None = None
    position_body_m: np.ndarray = field(default_factory=_copied(_BORE.position_body_m))
    rotation_body_from_optical: np.ndarray = field(
        default_factory=_copied(_BORE.rotation_body_from_optical)
    )
    source: str = _BORE.source
    status: str = _BORE.status


@dataclass(frozen=True)
class ForwardIrCamera(CameraGeometry):
    """Sim forward IR camera. Same 60° field, image reduced to 640×400."""

    name: str = _FORWARD_IR.name
    width: int = _FORWARD_IR.width
    height: int = _FORWARD_IR.height
    theta_h_rad: float = _FORWARD_IR.theta_h_rad
    f_px: float = _FORWARD_IR.f_px
    cx: float = _FORWARD_IR.cx
    cy: float = _FORWARD_IR.cy
    dist: np.ndarray | None = None
    position_body_m: np.ndarray = field(default_factory=_copied(_FORWARD_IR.position_body_m))
    rotation_body_from_optical: np.ndarray = field(
        default_factory=_copied(_FORWARD_IR.rotation_body_from_optical)
    )
    source: str = _FORWARD_IR.source
    status: str = _FORWARD_IR.status
