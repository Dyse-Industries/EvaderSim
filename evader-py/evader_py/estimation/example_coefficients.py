#!/usr/bin/env python
"""Coefficients and geometry the models use.

Where the sim model sets a value, that value is the one used. The round
numbers fill only the coefficients the sim model does not set. Nothing
here is measured. The sim file marks the body and the LED poses as
placeholders.
"""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from evader_py.estimation.car_dynamics import LINEAR, Parameters
from evader_py.geom.pinhole_frames import CameraGeometry, make_camera, optical_mount

_SDF_QUAD = "sim/assets/models/iris_downcam/model.sdf"
_HFOV_RAD = math.pi / 3.0

# Sim visual poses in the sim base_link frame. The SDF comment marks the
# chassis, wheel, and mass values as placeholders. These coordinates are the
# same kind of stand-in: they are not a measured CG-frame layout.
# 4-LED dual triangle (Mr Scott, 2026-12-03): two triangles share an edge.
# Row 0 = right-angle vertex on the shared edge, 1 = other shared-edge end,
# 2 = equilateral apex (forward), 3 = right-triangle third (rearward). Shared
# edge length 0.20 m. The detector solves one triangle and checks the pose
# against the rest. Expected to be replaced by the layout optimization.
# Change model.sdf with it.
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
    "sim/assets/models/evadersim_rover/model.sdf visual poses in base_link "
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
_ROVER_SDF = "sim/assets/models/evadersim_rover/model.sdf"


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
            steer_gain=1.0,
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
