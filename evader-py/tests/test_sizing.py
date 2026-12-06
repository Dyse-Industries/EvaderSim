"""Sizing formulas against the rounded figures in camera-localization-sizing.md.

The note was written for its own 4-LED layout (SIZING_NOTE_LAYOUT_BODY), not the car's.
"""

from __future__ import annotations

import math

import pytest

from evader_py.estimation.example_coefficients import SIZING_NOTE_LAYOUT_BODY, bore_camera
from evader_py.estimation.measurement import bearing_sigma, led_metrics, range_sigma
from evader_py.geom.pinhole_frames import focal_px

BORE = bore_camera()
METRICS = led_metrics(SIZING_NOTE_LAYOUT_BODY)


@pytest.mark.parametrize(
    "name, got, note, digits",
    [
        ("f at 60 deg", BORE.f_px, 1108.5, 1),
        ("f at 50 deg", focal_px(1280, math.radians(50.0)), 1372.5, 1),
        ("d_min", METRICS["d_min"], 0.156, 3),
        ("rho_rms", METRICS["rho_rms"], 0.304, 3),
        ("sigma_Z at 15 m", range_sigma(15.0, BORE.f_px, 0.3, METRICS["rho_rms"]), 0.20, 2),
        ("sqrt(T1) at 15 m, mm", bearing_sigma(15.0, BORE.f_px, 0.3, METRICS["N"]) * 1e3, 2.0, 1),
        ("1 deg at 15 m", 15.0 * math.radians(1.0), 0.26, 2),
    ],
)
def test_matches_sizing_note(name: str, got: float, note: float, digits: int) -> None:
    """The formula rounds to the figure printed in the sizing note."""
    assert round(got, digits) == round(note, digits), (
        f"{name}: formula gives {got}; the note shows {note}"
    )
