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
from evader_py.geom.pinhole_frames import CameraGeometry, make_camera, optical_mount

_SDF_QUAD = "sim/assets/models/iris_downcam/model.sdf"
_HFOV_RAD = math.pi / 3.0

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
_SHARED = 0.20
SIM_LED_LAYOUT_BODY = np.array(
    [
        [0.02, -0.10, 0.12],
        [0.02, 0.10, 0.12],
        [0.02 + _SHARED * math.sqrt(3.0) / 2.0, 0.0, 0.12],
        [0.02 - _SHARED, -0.10, 0.12],
    ],
    dtype=float,
)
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

# Scaled shared-edge layout for the heavy chassis (0.30 m shared edge vs 0.20 m nominal).
_HEAVY_SHARED = 0.30
HEAVY_LED_LAYOUT_BODY = np.array(
    [
        [0.03, -0.15, 0.12],
        [0.03, 0.15, 0.12],
        [0.03 + _HEAVY_SHARED * math.sqrt(3.0) / 2.0, 0.0, 0.12],
        [0.03 - _HEAVY_SHARED, -0.15, 0.12],
    ],
    dtype=float,
)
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

    The single-track model wants one rigid mass. The sim body link is 3 kg
    and the wheels are separate links, so this number is not that mass.
    """
    return 3.0, f"{_ROVER_SDF} base_link mass; file says the value is a placeholder"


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
        f"{_ROVER_SDF} wheel poses at x = 0.16 and x = -0.16 in base_link; "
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
        yaw_inertia=0.1,
        lf=0.16,
        lr=0.16,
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
        f"{_HEAVY_ROVER_SDF} wheel poses at x = ±0.24 in base_link; "
        "synthetic placeholder, not measured"
    )
    return replace(
        example_parameters(),
        mass=6.0,
        yaw_inertia=0.2,
        lf=0.24,
        lr=0.24,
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
        beacon_height_m=0.13,
        parameters=example_parameters,
    ),
    HEAVY_ROVER_MODEL: RoverPlatform(
        model=HEAVY_ROVER_MODEL,
        sdf_relpath=_HEAVY_ROVER_SDF,
        led_layout_body=HEAVY_LED_LAYOUT_BODY,
        beacon_height_m=0.14,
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
    return make_camera(
        "bore",
        1280,
        800,
        _HFOV_RAD,
        np.array([0.0, 0.0, -0.05]),
        optical_mount(0.0, math.pi / 2.0, 0.0),
        (
            f"{_SDF_QUAD} downcam_link pose 0 0 -0.05 0 1.5707963 0; "
            "1280×800 and 60° horizontal field from that sensor. "
            "Principal point is the image center. Distortion is unset."
        ),
    )


def forward_ir_camera() -> CameraGeometry:
    """Sim forward IR camera. Same 60° field, image reduced to 640×400."""
    return make_camera(
        "forward_ir",
        640,
        400,
        _HFOV_RAD,
        np.array([0.12, -0.03, 0.0]),
        optical_mount(0.0, 0.0, 0.0),
        (
            f"{_SDF_QUAD} fwdcam_ir_link pose 0.12 -0.03 0 0 0 0; "
            "640×400 is that sensor's rendered size, 60° field. "
            "Principal point is the image center. Distortion is unset."
        ),
    )
