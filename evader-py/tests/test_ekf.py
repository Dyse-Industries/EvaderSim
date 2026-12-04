"""Car filter algebra on the package's exercise models (evader_py.ekf). Not a vehicle trial."""

import warnings

import numpy as np
import pytest

from evader_py.ekf import (
    BRINGUP_SIGMA_C_PX,
    Estimate,
    correct_pixels,
    correct_pose,
    geometry_for,
    pixel_draft,
    pose_innovation,
    pose_sensor_covariance,
    predict,
    process_noise,
    sigma_for,
    with_calibration,
)
from evader_py.geometry import CameraGeometry, rodrigues, rodrigues_inverse
from evader_py.measurement import (
    NoMeasurement,
    PixelUpdate,
    _body_in_optical,
    beacon_pose,
    camera_in_map,
)
from evader_py.process import DYNAMIC, EULER, Model, Parameters, State
from evader_py.scenes import SIM_LED_LAYOUT_BODY

COMMAND = (0.2, 0.5)
GATE_PX = 5.0


@pytest.fixture
def camera(bore: CameraGeometry) -> tuple[np.ndarray, np.ndarray]:
    """Bore camera in the map, 15.17 m up, body aligned with the map."""
    return camera_in_map(np.array([0.0, 0.0, 15.17]), np.eye(3), bore)


@pytest.fixture
def prior(kinematic: Model) -> Estimate:
    """A calibrated estimate on a moving kinematic state."""
    motion = kinematic.initial(X=1.0, Y=-0.2, phi=0.3, v=2.0)
    return with_calibration(Estimate(motion.names, motion.values, np.eye(kinematic.n)))


@pytest.fixture
def predicted(prior: Estimate, kinematic: Model) -> Estimate:
    """One predict from the prior under the exercise command."""
    return predict(prior, COMMAND, kinematic, 0.0)


@pytest.fixture
def draft(
    predicted: Estimate, camera: tuple[np.ndarray, np.ndarray], bore: CameraGeometry
) -> PixelUpdate:
    """Pixel draft of the exercise scene."""
    out = pixel_draft(predicted, SIM_LED_LAYOUT_BODY, *camera, bore, 0.0)
    assert not isinstance(out, NoMeasurement), "the exercise scene has no LEDs in view"
    return out


def test_predict_follows_model_and_adds_process_noise(
    prior: Estimate, predicted: Estimate, kinematic: Model
) -> None:
    """Predict matches the model step, adds process noise, and leaves calibration alone."""
    motion = State(kinematic.names, prior.mean[: kinematic.n])
    assert np.allclose(
        predicted.mean[: kinematic.n], kinematic.step(motion, COMMAND, 0.0).values, atol=1e-12
    )
    assert (
        predicted.get("dist_k1") == 0.0 and predicted.get("cam_sigma_px") == BRINGUP_SIGMA_C_PX
    ), "predict moved the calibration"
    assert predicted.get("gyro_bias_z") == 0.0, "predict moved an IMU bias"
    transition = np.eye(len(prior.names))
    transition[: kinematic.n, : kinematic.n] = kinematic.jacobian_step(motion, COMMAND, 0.0)
    expected = transition @ prior.covariance @ transition.T + process_noise(
        prior.names, kinematic.dt
    )
    assert np.allclose(predicted.covariance, expected, atol=1e-9), (
        "predict covariance is not F P Fᵀ + Q"
    )
    quiet = predict(prior, COMMAND, kinematic, 0.0, process_noise_std={})
    assert np.allclose(quiet.covariance, transition @ prior.covariance @ transition.T, atol=1e-9), (
        "an empty process noise still added covariance"
    )
    q = process_noise(prior.names, kinematic.dt)
    for name in ("dist_k1", "cam_sigma_px", "gyro_bias_z"):
        i = prior.index(name)
        assert q[i, i] == 0.0, f"process noise reached the calibration name {name}"


def test_calibration_reaches_measurement(predicted: Estimate, bore: CameraGeometry) -> None:
    """The retained centroid std and distortion reach the measurement."""
    assert np.isclose(sigma_for(predicted), BRINGUP_SIGMA_C_PX), (
        "centroid std did not follow cam_sigma_px"
    )
    assert geometry_for(predicted, bore).dist is not None, (
        "retained distortion did not reach the camera"
    )
    assert pose_sensor_covariance().shape == (6, 6)


def test_pixel_update(predicted: Estimate, draft: PixelUpdate) -> None:
    """A matching centroid holds the mean, a gated one is ignored, and an offset moves it."""
    matched = correct_pixels(predicted, draft.predicted_px, draft, GATE_PX)
    assert np.allclose(matched.mean, predicted.mean, atol=1e-8), (
        "a measurement equal to the prediction moved the mean"
    )
    missed = correct_pixels(predicted, draft.predicted_px + np.array([50.0, 0.0]), draft, GATE_PX)
    assert missed is predicted, "an unassociated LED updated the estimate"
    biased = correct_pixels(predicted, draft.predicted_px + np.array([2.0, 0.0]), draft, GATE_PX)
    assert not np.allclose(biased.mean, predicted.mean), (
        "an associated centroid offset left the mean unchanged"
    )
    coasted = correct_pixels(predicted, draft.predicted_px, NoMeasurement.NO_ASSOCIATION, GATE_PX)
    assert coasted is predicted, "NoMeasurement replaced the prediction"


def test_pose_update(predicted: Estimate, camera: tuple[np.ndarray, np.ndarray]) -> None:
    """A pose equal to the prediction leaves the mean unchanged."""
    pose = beacon_pose(State(predicted.names, predicted.mean), *camera, 0.0)
    posed = correct_pose(predicted, pose, *camera, 0.0)
    assert np.allclose(posed.mean, predicted.mean, atol=1e-6), (
        "a pose equal to the prediction moved the mean"
    )


def test_pose_update_near_180_degrees(kinematic: Model, bore: CameraGeometry) -> None:
    """Down-looking camera: the beacon rotation in the optical frame is near 180°. A small
    detector rotation error must give a small rotation residual, never a ~2π wrap.
    """
    rng = np.random.default_rng(0)
    worst = 0.0
    for _ in range(300):
        camera = camera_in_map(
            np.array([0.0, 0.0, 20.0]), rodrigues(rng.normal(0.0, 0.03, 3)), bore
        )
        motion = kinematic.initial(phi=rng.uniform(-np.pi, np.pi))
        estimate = Estimate(
            motion.names, motion.values, np.diag([0.01, 0.01, 0.0025] + [0.01] * (kinematic.n - 3))
        )
        rotation, translation = _body_in_optical(State(motion.names, motion.values), *camera, 0.0)
        measured = np.concatenate(
            [translation, rodrigues_inverse(rotation @ rodrigues(rng.normal(0.0, 0.02, 3)))]
        )
        innov = pose_innovation(estimate, measured, *camera, 0.0)
        worst = max(worst, float(np.linalg.norm(innov.residual[3:])))
        posed = correct_pose(estimate, measured, *camera, 0.0)
        assert abs(posed.get("phi") - estimate.get("phi")) < 0.1, (
            "one pose update threw the heading"
        )
    assert worst < 0.2, f"rotation residual {worst:.2f} rad for a 0.02 rad detector error"


def test_singular_dynamic_step_keeps_estimate(parameters: Parameters) -> None:
    """A singular dynamic step keeps the estimate and warns."""
    dynamic = Model(parameters, 0.05, DYNAMIC, EULER)
    motion = dynamic.initial(vx=0.0, vy=0.1)
    stopped = Estimate(motion.names, motion.values, np.eye(dynamic.n))
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        held = predict(stopped, (0.0, 0.0), dynamic)
    assert held is stopped and caught, "a singular dynamic step did not keep the estimate"


def test_kinematic_predict_from_rest(kinematic: Model) -> None:
    """A kinematic predict runs from rest and accelerates from the achieved throttle."""
    rest = kinematic.initial()
    rest_prior = Estimate(rest.names, rest.values, np.eye(kinematic.n))
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        stepped = predict(rest_prior, (0.0, 0.0), kinematic)
    assert not caught and stepped is not rest_prior, "a kinematic step from rest did not run"
    rolling = kinematic.initial(duty=1.0, preload=(0.0, 1.0))
    advanced = predict(
        Estimate(rolling.names, rolling.values, np.eye(kinematic.n)), (0.0, 1.0), kinematic
    )
    assert advanced.get("v") > 0.0, "predict did not accelerate from the achieved throttle"
