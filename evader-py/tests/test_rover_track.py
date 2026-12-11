"""The rover track state machine: start, update, skip, coast, loss and restart."""

from __future__ import annotations

import math

import numpy as np
import pytest

from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model, State
from evader_py.estimation.defaults import SIM_LED_LAYOUT_BODY, BoreCamera, ExampleParameters
from evader_py.estimation.ekf_measurement import predict_pixels
from evader_py.estimation.track import (
    PoseFix,
    RoverTrack,
    TrackConfig,
    TrackState,
    pose_fix,
)

HEIGHT = 0.13
CAM_POS = np.array([0.0, 0.0, 20.0])
DOWN = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])  # optical z straight down
GEOMETRY = BoreCamera()
DT_NS = round(1e9 / 30)
T0 = 1_000_000_000
COMMAND = (0.0, 0.0)


def _track() -> RoverTrack:
    process = Model(ExampleParameters(), 1 / 30, KINEMATIC, RK2)
    config = TrackConfig(
        layout_body=SIM_LED_LAYOUT_BODY,
        beacon_height_m=HEIGHT,
        gate_px=15.0,
        cam_sigma_px=4.1,
        initial_std=(0.05, 0.05, 0.02, 0.5),
        lost_after_s=0.5,
        locked_hold_s=0.2,
    )
    return RoverTrack(process, config)


def _centroids(track: RoverTrack, x: float, y: float, phi: float) -> tuple[np.ndarray, list[int]]:
    truth = track.process.initial(X=x, Y=y, phi=phi)
    pred = predict_pixels(
        State(truth.names, truth.values), SIM_LED_LAYOUT_BODY, CAM_POS, DOWN, GEOMETRY, HEIGHT
    )
    index = np.flatnonzero(pred.in_image)
    return pred.pixels[index], [int(i) for i in index]


def _frame(track: RoverTrack, t_ns: int, fix: PoseFix | None, centroids, led_ids):  # noqa: ANN001, ANN202
    return track.frame(t_ns, COMMAND, fix, centroids, led_ids, CAM_POS, DOWN, GEOMETRY)


def _started() -> RoverTrack:
    track = _track()
    result = _frame(track, T0, PoseFix(0.0, 0.0, HEIGHT, 0.3), np.empty((0, 2)), [])
    assert result is not None and result.started
    return track


def test_pose_fix_places_the_detector_pose_in_the_map() -> None:
    """Straight down: optical (1, 2, 19.87) is map (1, -2, 0.13); identity body x is map east."""
    fix = pose_fix((1.0, 2.0, 19.87), (0.0, 0.0, 0.0, 1.0), DOWN, CAM_POS)
    assert (fix.x, fix.y, fix.z, fix.yaw) == pytest.approx((1.0, -2.0, 0.13, 0.0))


def test_acquiring_until_a_pose_fix_starts_the_filter() -> None:
    """A frame without a fix does not start it; the start frame is not also pixel-updated."""
    track = _track()
    assert track.state(T0) is TrackState.ACQUIRING
    centroids, ids = _centroids(track, 0.0, 0.0, 0.3)
    result = _frame(track, T0, None, centroids, ids)
    assert result is not None and not result.started and track.estimate is None
    result = _frame(track, T0, PoseFix(0.0, 0.0, HEIGHT, 0.3), centroids, ids)
    assert result is not None and result.started and result.innovation is None
    assert track.state(T0) is TrackState.LOCKED
    assert track.estimate.get("phi") == pytest.approx(0.3)


def test_frame_predicts_to_its_stamp_and_updates() -> None:
    """The next frame moves filter time to its stamp and its centroids associate."""
    track = _started()
    centroids, ids = _centroids(track, 0.02, 0.0, 0.3)
    result = _frame(track, T0 + DT_NS, None, centroids, ids)
    assert result is not None and result.innovation is not None
    assert track.t_ns == T0 + DT_NS and track.last_fix_ns == T0 + DT_NS


def test_older_frame_is_skipped_and_predicted_does_not_move_filter_time() -> None:
    """A frame older than the filter returns None; ``predicted`` leaves the track as it is."""
    track = _started()
    assert track.predicted(T0 + 5 * DT_NS, COMMAND) is not None
    assert track.t_ns == T0
    _frame(track, T0 + 2 * DT_NS, None, np.empty((0, 2)), [])
    assert _frame(track, T0 + DT_NS, None, np.empty((0, 2)), []) is None
    assert track.t_ns == T0 + 2 * DT_NS


def test_coasting_then_lost_then_restart() -> None:
    """No association: LOCKED, then COASTING after locked_hold_s, LOST after lost_after_s."""
    track = _started()
    assert track.state(T0 + 100_000_000) is TrackState.LOCKED
    assert track.state(T0 + 300_000_000) is TrackState.COASTING
    assert not track.check_lost(T0 + 400_000_000)
    t_lost = T0 + 600_000_000
    result = _frame(track, t_lost, None, np.empty((0, 2)), [])
    assert result is not None and result.lost and track.estimate is None
    assert track.state(t_lost) is TrackState.LOST and track.losses == 1
    result = _frame(track, t_lost + DT_NS, PoseFix(1.0, 1.0, HEIGHT, -0.5), np.empty((0, 2)), [])
    assert result is not None and result.started
    assert track.state(t_lost + DT_NS) is TrackState.LOCKED
    assert track.estimate.get("X") == pytest.approx(1.0)
    assert math.isfinite(track.estimate.get("v"))
