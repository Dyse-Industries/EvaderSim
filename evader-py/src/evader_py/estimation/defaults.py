#!/usr/bin/env python
"""Coefficients and geometry the models use.

Where the sim model sets a value, that value is the one used. The round
numbers fill only the coefficients the sim model does not set. Nothing
here is measured. The sim file marks the body and the LED poses as
placeholders.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from evader_py.estimation.car_dynamics import LINEAR, Parameters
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


_ROUND_SOURCE = "round number; the sim model does not set this coefficient. Not a field fit"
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
_NOMINAL_MASS, _NOMINAL_IZZ, _NOMINAL_LF, _NOMINAL_LR = 3.0, 0.1, 0.16, 0.16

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
_HEAVY_MASS, _HEAVY_IZZ, _HEAVY_LF, _HEAVY_LR = 6.0, 0.2, 0.24, 0.24
SIM_LED_RADIUS_M = 0.035

HEAVY_LED_SOURCE = (
    f"{_HEAVY_ROVER_SDF} led_<i> link poses in base_link "
    "(4-LED shared-edge right + equilateral, 0.30 m shared edge); "
    "synthetic heavier platform, not measured"
)


@dataclass(frozen=True)
class RoverPlatform:
    """Declared LED layout and rover coefficients for one Gazebo rover model name."""

    model: str
    sdf_relpath: str
    led_layout_body: np.ndarray
    beacon_height_m: float
    parameters: Callable[[], Parameters]


def sim_body_mass_placeholder() -> tuple:
    """Body-link mass written in the sim model, with its provenance.

    The single-track model wants one rigid mass. The sim body link is
    separate from the wheels, so this number is not that mass.
    """
    return _NOMINAL_MASS, f"{_ROVER_SDF} base_link mass; file says the value is a placeholder"


def _copied(values: np.ndarray) -> Callable[[], np.ndarray]:
    """A default factory that returns a fresh copy of ``values``."""
    source = np.array(values, dtype=float, copy=True)

    def copy() -> np.ndarray:
        return np.array(source, dtype=float, copy=True)

    return copy


_EXAMPLE_MASS, _EXAMPLE_MASS_SOURCE = sim_body_mass_placeholder()
_EXAMPLE_INERTIA_SOURCE = (
    f"{_ROVER_SDF} base_link inertia izz; the wheels are separate links, "
    "so this is not the single-track yaw inertia. The file says the value is a placeholder"
)
_EXAMPLE_AXLE_SOURCE = (
    f"{_ROVER_SDF} wheel poses at x = {_NOMINAL_LF} and x = -{_NOMINAL_LR} in base_link; "
    "the body origin is not a measured center of gravity. "
    "The file says the chassis values are placeholders"
)
_EXAMPLE_PROVENANCE = (
    ("mass", "placeholder", _EXAMPLE_MASS_SOURCE),
    ("yaw_inertia", "placeholder", _EXAMPLE_INERTIA_SOURCE),
    ("lf", "placeholder", _EXAMPLE_AXLE_SOURCE),
    ("lr", "placeholder", _EXAMPLE_AXLE_SOURCE),
)
_HEAVY_MASS_SOURCE = f"{_HEAVY_ROVER_SDF} base_link mass; synthetic placeholder, not measured"
_HEAVY_INERTIA_SOURCE = (
    f"{_HEAVY_ROVER_SDF} base_link inertia izz; wheels are separate links; "
    "synthetic placeholder, not measured"
)
_HEAVY_AXLE_SOURCE = (
    f"{_HEAVY_ROVER_SDF} wheel poses at x = {_HEAVY_LF} and x = -{_HEAVY_LR} in base_link; "
    "synthetic placeholder, not measured"
)
_HEAVY_PROVENANCE = (
    ("mass", "placeholder", _HEAVY_MASS_SOURCE),
    ("yaw_inertia", "placeholder", _HEAVY_INERTIA_SOURCE),
    ("lf", "placeholder", _HEAVY_AXLE_SOURCE),
    ("lr", "placeholder", _HEAVY_AXLE_SOURCE),
    (
        "motor_gain",
        "placeholder",
        f"{_HEAVY_ROVER_SDF} reduced throttle multiplier stand-in; not measured",
    ),
    (
        "steer_gain",
        "placeholder",
        f"{_HEAVY_ROVER_SDF} reduced steer multiplier stand-in; not measured",
    ),
    (
        "throttle_gain",
        "placeholder",
        f"{_HEAVY_ROVER_SDF} reduced throttle multiplier stand-in; not measured",
    ),
)


@dataclass(frozen=True)
class ExampleParameters(Parameters):
    """The rover coefficients.

    Round numbers fill every coefficient the sim model does not set. Mass,
    yaw inertia, and the axle distances are the sim model's placeholders.
    Nothing in the set is measured.
    """

    mass: float = _EXAMPLE_MASS
    yaw_inertia: float = _NOMINAL_IZZ
    lf: float = _NOMINAL_LF
    lr: float = _NOMINAL_LR
    cornering_front: float = 10.0
    cornering_rear: float = 10.0
    motor_gain: float = 1.0
    motor_speed_gain: float = 0.0
    rolling_resistance: float = 0.0
    drag: float = 0.0
    steer_gain: float = (
        0.195  # path curvature on the 2026-12-08 11:37 sim bag (estimator.ipynb section 6)
    )
    steer_offset: float = 0.0
    steer_time_constant: float = 0.2
    steer_delay: float = 0.1
    throttle_gain: float = 1.0
    throttle_offset: float = 0.0
    throttle_deadzone: float = 0.0
    throttle_slew: float = math.inf
    throttle_time_constant: float = 0.2
    throttle_delay: float = 0.1
    tire: str = LINEAR
    status: str = "example"
    source: str = _ROUND_SOURCE
    provenance: tuple[tuple[str, str, str], ...] = _EXAMPLE_PROVENANCE


@dataclass(frozen=True)
class HeavyParameters(ExampleParameters):
    """Rover coefficients for ``evadersim_rover_heavy`` (heavier, longer wheelbase, lower gains)."""

    mass: float = _HEAVY_MASS
    yaw_inertia: float = _HEAVY_IZZ
    lf: float = _HEAVY_LF
    lr: float = _HEAVY_LR
    motor_gain: float = 0.5
    steer_gain: float = 0.7
    throttle_gain: float = 0.5
    provenance: tuple[tuple[str, str, str], ...] = _HEAVY_PROVENANCE


_ROVER_PLATFORMS: dict[str, RoverPlatform] = {
    DEFAULT_ROVER_MODEL: RoverPlatform(
        model=DEFAULT_ROVER_MODEL,
        sdf_relpath=_ROVER_SDF,
        led_layout_body=SIM_LED_LAYOUT_BODY,
        beacon_height_m=_NOMINAL_HEIGHT,
        parameters=ExampleParameters,
    ),
    HEAVY_ROVER_MODEL: RoverPlatform(
        model=HEAVY_ROVER_MODEL,
        sdf_relpath=_HEAVY_ROVER_SDF,
        led_layout_body=HEAVY_LED_LAYOUT_BODY,
        beacon_height_m=_HEAVY_HEIGHT,
        parameters=HeavyParameters,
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
