"""The bore IR reproduction: geometry against the pixel prediction, and the LED comparison."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest

from evader_py.estimation.beacon_detector import detect_leds
from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model
from evader_py.estimation.defaults import SIM_LED_LAYOUT_BODY, bore_camera, example_parameters
from evader_py.estimation.ekf_measurement import predict_pixels
from evader_py.estimation.ir_reproduction import (
    LedSpotModel,
    compare_leds,
    ir_difference,
    render_ir,
)

HEIGHT = 0.13
POSE = (0.0, 3.0, 1.2)
DOWN = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])  # optical z down


def _geometry():  # noqa: ANN202
    return replace(bore_camera(), dist=None)


def _camera(altitude_m: float) -> np.ndarray:
    return np.array([0.0, 3.0, altitude_m])


def _render(altitude_m: float = 20.0, model: LedSpotModel | None = None):  # noqa: ANN202
    return render_ir(
        POSE, SIM_LED_LAYOUT_BODY, HEIGHT, _camera(altitude_m), DOWN, _geometry(), model
    )


def test_reproduction_has_the_raw_frame_shape_and_background() -> None:
    """mono8, 1280x800, background level away from the LEDs."""
    image, leds = _render()
    assert image.dtype == np.uint8
    assert image.shape == (800, 1280)
    assert len(leds) == len(SIM_LED_LAYOUT_BODY)
    assert image[0, 0] == LedSpotModel().background_dn
    assert image.max() == 255


def test_led_centroids_match_the_estimator_pixel_prediction() -> None:
    """Disk centroids sit on the estimator's predicted pixels, LED for LED."""
    process = Model(example_parameters(), 1 / 30, KINEMATIC, RK2)
    state = process.initial(preload=(0.0, 0.0), X=POSE[0], Y=POSE[1], phi=POSE[2])
    prediction = predict_pixels(
        state, SIM_LED_LAYOUT_BODY, _camera(20.0), DOWN, _geometry(), HEIGHT
    )
    _, leds = _render()
    for led in leds:
        assert led.centroid_px == pytest.approx(tuple(prediction.pixels[led.led_id]), abs=0.05)


@pytest.mark.parametrize("altitude_m", [10.0, 20.0, 30.0])
def test_disk_area_follows_one_over_depth_squared(altitude_m: float) -> None:
    """Looking straight down, the drawn area is pi * (f r / depth)^2."""
    _, leds = _render(altitude_m)
    f = _geometry().f_px
    r = LedSpotModel().radius_m
    for led in leds:
        assert led.area_px == pytest.approx(math.pi * (f * r / led.depth_m) ** 2, rel=0.05)


def test_detector_finds_the_rendered_leds() -> None:
    """The detector's centroids on the reproduction are the rendered centroids."""
    image, leds = _render()
    blobs = detect_leds(image, 200, 1, 400)
    assert len(blobs) == len(leds)
    for led in leds:
        nearest = np.min(np.hypot(*(blobs - led.centroid_px).T))
        assert nearest < 0.3


def test_comparison_of_the_reproduction_with_itself_is_exact() -> None:
    """Area ratio 1 and no offset when the real frame is the model."""
    image, leds = _render()
    for row in compare_leds(image, leds):
        assert row.area_ratio == pytest.approx(1.0, abs=0.02)
        assert row.offset_norm_px == pytest.approx(0.0, abs=0.02)
    assert not ir_difference(image, image).any()


def test_comparison_reports_a_shift_and_a_dimmer_lamp() -> None:
    """A frame 2 px right reads as +2 px in u; a half-bright frame as area ratio 0.5."""
    image, leds = _render()
    shifted = np.roll(image, 2, axis=1)
    for row in compare_leds(shifted, leds, margin_px=4):
        assert row.offset_px[0] == pytest.approx(2.0, abs=0.05)
        assert row.offset_px[1] == pytest.approx(0.0, abs=0.05)
    dim, _ = _render(model=LedSpotModel(spot_dn=128.0))
    for row in compare_leds(dim, leds):
        assert row.area_ratio == pytest.approx(127.0 / 254.0, abs=0.02)


def test_comparison_ignores_a_flat_body_plate_around_the_leds() -> None:
    """A uniform plate under the LEDs (not in the model) leaves the ratio at 1."""
    image, leds = _render()
    plated = np.maximum(image, 12).astype(np.uint8)
    for row in compare_leds(plated, leds):
        assert row.area_ratio == pytest.approx(1.0, abs=0.05)


def test_leds_facing_away_or_behind_are_not_drawn() -> None:
    """Camera under the ground looking up sees the disks' backs; camera looking up sees none."""
    up = np.diag([1.0, 1.0, 1.0])  # optical z up, camera below the beacon plane
    image, leds = render_ir(
        POSE, SIM_LED_LAYOUT_BODY, HEIGHT, np.array([0.0, 3.0, -5.0]), up, _geometry()
    )
    assert leds == []
    assert image.max() == LedSpotModel().background_dn
