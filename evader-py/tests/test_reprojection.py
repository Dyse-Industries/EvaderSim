"""The estimator's per-frame reprojection and the bore semantic image drawn from it."""

from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest

from evader_py.estimation import ekf
from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model
from evader_py.estimation.defaults import SIM_LED_LAYOUT_BODY, bore_camera, example_parameters
from evader_py.estimation.reprojection import (
    UNIDENTIFIED_BGR,
    draw_bore_semantic,
    frame_reprojection,
    led_color,
)

HEIGHT = 0.13
CAM_POS = np.array([0.0, 3.0, 20.0])
CAM_ROT = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])  # looking down


def _estimate() -> ekf.Estimate:
    process = Model(example_parameters(), 1 / 30, KINEMATIC, RK2)
    state = process.initial(preload=(0.0, 0.0), X=0.0, Y=3.0, phi=1.5708)
    std = np.zeros(process.n)
    for name, s in zip(("X", "Y", "phi", "v"), (0.05, 0.05, 0.02, 0.5), strict=True):
        std[process.names.index(name)] = s
    return ekf.with_calibration(ekf.Estimate(state.names, state.values, np.diag(std**2)))


def _geometry():  # noqa: ANN202
    return replace(bore_camera(), dist=None)


def _frame(offset_px: float):  # noqa: ANN202
    """One update on centroids shifted by ``offset_px`` from the prediction, ids given."""
    estimate = _estimate()
    geometry = _geometry()
    draft = ekf.pixel_draft(estimate, SIM_LED_LAYOUT_BODY, CAM_POS, CAM_ROT, geometry, HEIGHT)
    centroids = draft.predicted_px + offset_px
    ids = [int(i) for i in draft.led_index]
    innov = ekf.pixel_innovation(estimate, centroids, draft, 15.0, led_ids=ids)
    after = ekf.apply(estimate, innov)
    return (
        draft,
        innov,
        frame_reprojection(
            after, draft, innov, SIM_LED_LAYOUT_BODY, CAM_POS, CAM_ROT, geometry, HEIGHT
        ),
    )


def test_reprojection_records_the_update_pairs_by_led_id() -> None:
    """Every LED is matched, residuals are the centroid offset, the pose is the posterior."""
    draft, _, frame = _frame(1.0)
    assert frame.updated
    assert sorted(frame.matched_led_ids) == sorted(int(i) for i in draft.led_index)
    np.testing.assert_allclose(frame.centroids_px - frame.predicted_px, 1.0)
    assert frame.rms_residual_px == pytest.approx(np.sqrt(2.0))
    assert len(frame.led_ids) == len(SIM_LED_LAYOUT_BODY)
    assert np.all(frame.depth_m == pytest.approx(20.0 - HEIGHT - 0.12, abs=1e-6))


def test_update_moves_the_reprojection_toward_the_centroids() -> None:
    """After the update the reprojected LEDs sit closer to the centroids than the prediction."""
    _, _, frame = _frame(2.0)
    order = [list(frame.led_ids).index(i) for i in frame.matched_led_ids]
    after = np.linalg.norm(frame.reprojected_px[order] - frame.centroids_px, axis=1)
    before = np.linalg.norm(frame.predicted_px - frame.centroids_px, axis=1)
    assert np.all(after < before)


def test_no_association_keeps_the_prediction_and_no_pairs() -> None:
    """A frame with nothing associated still reprojects the estimate, with no residual."""
    estimate = _estimate()
    geometry = _geometry()
    draft = ekf.pixel_draft(estimate, SIM_LED_LAYOUT_BODY, CAM_POS, CAM_ROT, geometry, HEIGHT)
    frame = frame_reprojection(
        estimate, draft, None, SIM_LED_LAYOUT_BODY, CAM_POS, CAM_ROT, geometry, HEIGHT
    )
    assert not frame.updated
    assert len(frame.matched_led_ids) == 0
    assert np.isnan(frame.rms_residual_px)
    np.testing.assert_allclose(frame.reprojected_px, draft.predicted_px)


def test_semantic_image_draws_blobs_rings_and_text() -> None:
    """Blob dots take their LED colour, unidentified blobs grey; the rings follow the estimate."""
    _, _, frame = _frame(1.0)
    geometry = _geometry()
    gray = np.zeros((geometry.height, geometry.width), dtype=np.uint8)
    blobs = frame.centroids_px
    ids = list(frame.matched_led_ids)
    ids[-1] = -1
    image = draw_bore_semantic(
        gray,
        blobs_px=blobs,
        blob_led_ids=ids,
        reprojection=frame,
        f_px=geometry.f_px,
        led_radius_m=0.035,
        status="LOCKED",
    )
    assert image.shape == (geometry.height, geometry.width, 3)
    u, v = (round(c) for c in blobs[0])
    assert tuple(int(c) for c in image[v, u]) == led_color(ids[0])
    u, v = (round(c) for c in blobs[-1])
    assert tuple(int(c) for c in image[v, u]) == UNIDENTIFIED_BGR
    assert image[:30, :300].any()  # the status text


def test_semantic_image_without_estimate() -> None:
    """No reprojection (estimator not running): detections only, no failure."""
    gray = np.full((40, 60), 10, dtype=np.uint8)
    image = draw_bore_semantic(
        gray,
        blobs_px=np.array([[30.0, 20.0]]),
        blob_led_ids=None,
        reprojection=None,
        f_px=500.0,
        led_radius_m=0.035,
        status="NO TRACK",
    )
    assert tuple(int(c) for c in image[20, 30]) == UNIDENTIFIED_BGR
