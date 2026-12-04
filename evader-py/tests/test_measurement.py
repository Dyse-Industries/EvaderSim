"""Beacon measurement model (evader_py.measurement). Algebra, not a vehicle trial."""
import math
from dataclasses import replace

import numpy as np

from evader_py.geometry import numerical_jacobian, rodrigues
from evader_py.measurement import (NoMeasurement, associate, beacon_pose, camera_in_map, pixel_jacobian,
                                   pixel_measurement, pose_correction, predict_pixels)
from evader_py.process import State
from evader_py.scenes import SIM_LED_LAYOUT_BODY, forward_ir_camera

LEDS = SIM_LED_LAYOUT_BODY
ORIGIN = State(("X", "Y", "phi"), np.zeros(3))
SAMPLE = State(("X", "Y", "phi"), np.array([1.5, -0.4, 0.3]))
ON_AXIS = np.zeros((1, 3))


def test_mounts_are_rotations(bore):
    for camera in (bore, forward_ir_camera()):
        assert abs(np.linalg.det(camera.rotation_body_from_optical) - 1.0) <= 1e-12, camera.name


def test_bore_axis_hits_principal_point(bore, nadir):
    prediction = predict_pixels(ORIGIN, ON_AXIS, *nadir, bore, 0.0)
    assert np.allclose(prediction.pixels, [[bore.cx, bore.cy]])


def test_nadir_translation_jacobian(bore, nadir):
    jacobian = pixel_jacobian(ORIGIN, ON_AXIS, *nadir, bore, 0.0)[0]
    f = bore.f_px / 15.0
    assert np.allclose(jacobian, [[0.0, -f, 0.0], [-f, 0.0, 0.0]], atol=1e-9), "does not match f/Z"


def test_pixel_jacobian_matches_central_difference(bore, nadir):
    distorted = replace(bore, dist=np.array([-0.2, 0.05, 0.001, -0.002, 0.01, 0.0, 0.0, 0.0]))
    analytic = pixel_jacobian(SAMPLE, LEDS, *nadir, distorted, 0.12)
    numeric = numerical_jacobian(
        lambda point: predict_pixels(State(SAMPLE.names, point), LEDS, *nadir, distorted, 0.12).pixels.ravel(),
        SAMPLE.values, 1e-6)
    assert np.allclose(analytic.reshape(-1, 3), numeric, atol=1e-6)


def test_beacon_pose_in_map_aligned_camera():
    pose = beacon_pose(State(("X", "Y", "phi"), np.array([1.0, 0.0, 0.3])), np.zeros(3), np.eye(3), 2.0)
    assert np.allclose(pose[:3], [1.0, 0.0, 2.0]), "translation"
    assert np.allclose(pose[3:], [0.0, 0.0, 0.3], atol=1e-12), "yaw"


def test_speed_does_not_move_pixels(kinematic, bore):
    full = kinematic.initial(X=1.0, Y=-0.2, phi=0.3, v=2.0)
    center, rotation = camera_in_map(np.array([0.0, 0.0, 15.17]), np.eye(3), bore)
    pixels = predict_pixels(full, LEDS, center, rotation, bore, 0.0).pixels
    bumped = full.values.copy()
    bumped[full.index("v")] += 1.0
    assert np.allclose(predict_pixels(State(full.names, bumped), LEDS, center, rotation, bore, 0.0).pixels, pixels)


def test_camera_rotation_moves_image(bore, nadir):
    position, optical = nadir
    angle = 1e-6

    def rate(turn):
        hi = predict_pixels(ORIGIN, ON_AXIS, position, rodrigues(turn) @ optical, bore, 0.0).pixels
        lo = predict_pixels(ORIGIN, ON_AXIS, position, rodrigues(-turn) @ optical, bore, 0.0).pixels
        return float(np.linalg.norm((hi - lo) / (2.0 * angle)))

    for axis in range(2):
        turn = np.zeros(3)
        turn[axis] = angle
        assert abs(rate(turn) - bore.f_px) / bore.f_px <= 1e-4, "a nadir tilt does not move f pixels per radian"
    assert rate(np.array([0.0, 0.0, angle])) <= 1e-4, "camera yaw moves an on-axis point"


def test_associate():
    pairs = associate(np.array([[10.0, 10.0], [40.0, 12.0]]),
                      np.array([[10.2, 9.7], [80.0, 80.0], [41.0, 12.5]]), 5.0)
    assert pairs == [(0, 0), (1, 2)]


def test_pose_correction():
    assert pose_correction(3, [0.1, 0.4], 0.2) is None, "three points must not produce a pose correction"
    assert pose_correction(4, [0.2, 0.9], None) is None, "an unset separation bound must not accept a pose"
    assert pose_correction(4, [0.2, 0.9], 0.5) == 0, "a separated candidate was not accepted"
    assert pose_correction(4, [0.20, 0.21], 0.05) is None, "an unseparated pair was accepted"


def test_pixel_measurement(bore, nadir):
    update = pixel_measurement(SAMPLE, LEDS, *nadir, bore, 0.12, sigma_c_px=0.3)
    assert not isinstance(update, NoMeasurement), "the sample LEDs are outside the image"
    n = 2 * len(update.led_index)
    assert update.covariance.shape == (n, n)
    assert abs(math.sqrt(update.covariance[0, 0]) - 0.3) <= 1e-12, "the image term is not sigma_c"
    assert np.allclose(update.covariance, 0.3 ** 2 * np.eye(n)), "not independent centroid noise"
    assert pixel_measurement(SAMPLE, LEDS, None, nadir[1], bore, 0.12, 0.3) is NoMeasurement.CAMERA_POSE_UNAVAILABLE


def test_cg_height_state_replaces_argument(bore, nadir):
    named = State(("X", "Y", "cg_height", "phi"), np.array([SAMPLE.get("X"), SAMPLE.get("Y"), 0.12, SAMPLE.get("phi")]))
    by_name = predict_pixels(named, LEDS, *nadir, bore, 0.0)
    by_arg = predict_pixels(SAMPLE, LEDS, *nadir, bore, 0.12)
    assert np.allclose(by_name.pixels, by_arg.pixels)
