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
from dataclasses import dataclass, replace

import numpy as np

from evader_py.estimation.car_dynamics import LINEAR, Parameters
from evader_py.estimation.description import (
    camera_from_urdf,
    led_disk_radius,
    model_urdf_text,
    rover_geometry_from_urdf,
    rover_rigid_body,
)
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
# are checked against this layout, not the one on the car.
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

_NOMINAL = model_urdf_text(DEFAULT_ROVER_MODEL)
_HEAVY = model_urdf_text(HEAVY_ROVER_MODEL)
SIM_LED_LAYOUT_BODY, _NOMINAL_HEIGHT = rover_geometry_from_urdf(_NOMINAL)
HEAVY_LED_LAYOUT_BODY, _HEAVY_HEIGHT = rover_geometry_from_urdf(_HEAVY)
_NOMINAL_MASS, _NOMINAL_IZZ, _NOMINAL_LF, _NOMINAL_LR = rover_rigid_body(_NOMINAL)
_HEAVY_MASS, _HEAVY_IZZ, _HEAVY_LF, _HEAVY_LR = rover_rigid_body(_HEAVY)
SIM_LED_RADIUS_M = led_disk_radius(_NOMINAL)

HEAVY_LED_SOURCE = (
    f"{_HEAVY_ROVER_SDF} led_<i> link poses in base_link "
    "(4-LED shared-edge right + equilateral, 0.30 m shared edge); "
    "synthetic heavier platform, not measured"
)


@dataclass(frozen=True)
class RoverPlatform:
    """Declared LED layout and car coefficients for one Gazebo rover model name."""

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


def example_parameters() -> Parameters:
    """The car coefficients.

    Round numbers fill every coefficient the sim model does not set. Mass,
    yaw inertia, and the axle distances are the sim model's placeholders,
    and that replacement always runs. Nothing in the set is measured.
    """
    mass, mass_source = sim_body_mass_placeholder()
    inertia_source = (
        f"{_ROVER_SDF} base_link inertia izz; the wheels are separate links, "
        "so this is not the single-track yaw inertia. The file says the value is a placeholder"
    )
    axle_source = (
        f"{_ROVER_SDF} wheel poses at x = {_NOMINAL_LF} and x = -{_NOMINAL_LR} in base_link; "
        "the body origin is not a measured center of gravity. "
        "The file says the chassis values are placeholders"
    )
    return replace(
        Parameters(
            mass=1.0,
            yaw_inertia=1.0,
            lf=1.0,
            lr=1.0,
            cornering_front=10.0,
            cornering_rear=10.0,
            motor_gain=1.0,
            motor_speed_gain=0.0,
            rolling_resistance=0.0,
            drag=0.0,
            steer_gain=0.195,  # path curvature on the 2026-12-08 11:37 sim bag (estimator.ipynb section 6)
            steer_offset=0.0,
            steer_time_constant=0.2,
            steer_delay=0.1,
            throttle_gain=1.0,
            throttle_offset=0.0,
            throttle_deadzone=0.0,
            throttle_slew=math.inf,
            throttle_time_constant=0.2,
            throttle_delay=0.1,
            tire=LINEAR,
            status="example",
            source=_ROUND_SOURCE,
        ),
        mass=mass,
        yaw_inertia=_NOMINAL_IZZ,
        lf=_NOMINAL_LF,
        lr=_NOMINAL_LR,
        provenance=(
            ("mass", "placeholder", mass_source),
            ("yaw_inertia", "placeholder", inertia_source),
            ("lf", "placeholder", axle_source),
            ("lr", "placeholder", axle_source),
        ),
    )


def heavy_parameters() -> Parameters:
    """Car coefficients for ``evadersim_rover_heavy`` (heavier, longer wheelbase, lower gains)."""
    mass_source = f"{_HEAVY_ROVER_SDF} base_link mass; synthetic placeholder, not measured"
    inertia_source = (
        f"{_HEAVY_ROVER_SDF} base_link inertia izz; wheels are separate links; "
        "synthetic placeholder, not measured"
    )
    axle_source = (
        f"{_HEAVY_ROVER_SDF} wheel poses at x = {_HEAVY_LF} and x = -{_HEAVY_LR} in base_link; "
        "synthetic placeholder, not measured"
    )
    return replace(
        example_parameters(),
        mass=_HEAVY_MASS,
        yaw_inertia=_HEAVY_IZZ,
        lf=_HEAVY_LF,
        lr=_HEAVY_LR,
        motor_gain=0.5,
        steer_gain=0.7,
        throttle_gain=0.5,
        status="example",
        provenance=(
            ("mass", "placeholder", mass_source),
            ("yaw_inertia", "placeholder", inertia_source),
            ("lf", "placeholder", axle_source),
            ("lr", "placeholder", axle_source),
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
        ),
    )


_ROVER_PLATFORMS: dict[str, RoverPlatform] = {
    DEFAULT_ROVER_MODEL: RoverPlatform(
        model=DEFAULT_ROVER_MODEL,
        sdf_relpath=_ROVER_SDF,
        led_layout_body=SIM_LED_LAYOUT_BODY,
        beacon_height_m=_NOMINAL_HEIGHT,
        parameters=example_parameters,
    ),
    HEAVY_ROVER_MODEL: RoverPlatform(
        model=HEAVY_ROVER_MODEL,
        sdf_relpath=_HEAVY_ROVER_SDF,
        led_layout_body=HEAVY_LED_LAYOUT_BODY,
        beacon_height_m=_HEAVY_HEIGHT,
        parameters=heavy_parameters,
    ),
}


def rover_platform(model: str | None = None) -> RoverPlatform:
    """Return the declared platform for ``model`` (default: nominal ``evadersim_rover``)."""
    key = DEFAULT_ROVER_MODEL if model is None or model == "" else str(model)
    if key not in _ROVER_PLATFORMS:
        raise KeyError(f"unknown rover model {key!r}; known={sorted(_ROVER_PLATFORMS)}")
    return _ROVER_PLATFORMS[key]


def bore_camera() -> CameraGeometry:
    """Declared bore camera: 1280×800, 60° horizontal field, sim mount."""
    return camera_from_urdf(model_urdf_text("evadersim_quad"), "downcam", "bore")


def forward_ir_camera() -> CameraGeometry:
    """Sim forward IR camera. Same 60° field, image reduced to 640×400."""
    return camera_from_urdf(model_urdf_text("evadersim_quad"), "fwdcam_ir", "forward_ir")
