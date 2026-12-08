"""Synthetic rover track sequences for the coast and track-loss tests.

Not a test file. ``test_track_coast_and_loss.py`` builds its cases from these pieces,
and each case writes a log that ``analysis/notebooks/estimator.ipynb`` reads.

The loop mirrors ``ugv_estimator``'s filter path on one frame: predict on the held
RC command, then ``ekf.pixel_draft`` + ``ekf.pixel_innovation`` + ``ekf.apply``,
with the node's sim parameters (``config/sim.yaml``: 30 Hz process step, gate 15 px,
cam_sigma_px 4.1, initial std 0.05 m / 0.05 m / 0.02 rad / 0.5 m/s). It has no ROS
node, no detector, and no timers: those are the estimator-node layer.

The truth rover is the filter's own model (``KINEMATIC``, ``RK2``, the default rover's
coefficients), disturbed by white noise matched to ``ekf.PROCESS_NOISE_STD``. So these
cases check the filter against its own assumptions (ideal-model check). They say
nothing about the Gazebo rover or the field rover.

The quad hovers level at 20 m directly above the true rover (perfect follow, no
navigation error), so the camera pose the filter gets is exact.
"""

from __future__ import annotations

import json
import math
import os
from collections.abc import Callable
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from evader_py.estimation import ekf
from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model, State
from evader_py.estimation.defaults import bore_camera, rover_platform
from evader_py.estimation.ekf_measurement import predict_pixels
from evader_py.host.plant import quad as quad_model
from evader_py.host.scenario.filter_scenario_runner import PROFILES
from evader_py.host.stats import consistency

MOTION = ("X", "Y", "phi", "v")
REPO = Path(__file__).resolve().parents[2]
LOG_ENV = "EVADER_TEST_LOG_DIR"
DEFAULT_LOG_DIR = REPO / "sim" / "results" / "tests" / "track_coast"

# Kinds of frame a sequence step can be.
LOCKED = "locked"  # camera frame delivered
COAST = "coast"  # no camera frame (rover out of view, detector gap)
SPIKE = "spike"  # camera frame with every centroid shifted (quad pose glitch)


@dataclass
class Setup:
    """One sequence. Defaults are the node's sim parameters."""

    profile: str = "slalom"
    duration_s: float = 10.0
    dt: float = 1.0 / 30.0  # sim.yaml process_dt_s, one camera frame per step
    quad_height_m: float = 20.0  # follow height_m in sim.yaml
    gate_px: float = 15.0
    filter_sigma_px: float = ekf.BRINGUP_SIGMA_C_PX
    initial_std: tuple[float, float, float, float] = (0.05, 0.05, 0.02, 0.5)
    # Truth sensor and truth disturbance.
    centroid_std_px: float = ekf.BRINGUP_SIGMA_C_PX
    truth_noise: bool = True  # white noise matched to PROCESS_NOISE_STD on X, Y, phi, v
    partial_probability: float = 0.0  # frame shows 2 or 3 LEDs and carries no LED ids
    outlier_probability: float = 0.0  # frame gets one false centroid near the gate
    outlier_gate_fraction: tuple[float, float] = (1.05, 1.5)  # its distance / gate_px
    # Windows, in seconds from the start: (start, end) with no frames, or with a spike.
    coast: tuple[tuple[float, float], ...] = ()
    spike: tuple[tuple[float, float], ...] = ()
    spike_px: tuple[float, float] = (15.0, 30.0)  # shift magnitude range, drawn once per window
    spike_labeled: bool = True  # spike frames keep detector LED ids (no gate applies)


@dataclass
class Row:
    """One step of a sequence, after the update."""

    t: float
    kind: str
    command: list[float]
    truth: list[float]
    mean: list[float]
    std: list[float]
    nees: float
    logdet: float  # log-determinant of the X, Y, phi, v covariance
    nis: float | None = None  # of the applied pixel update, None when nothing associated
    nis_dof: int = 0
    pairs: int = 0
    wrong_pairs: int = 0  # pairs whose centroid did not come from the paired LED
    outlier: bool = False  # the frame carried one false centroid
    outlier_paired: bool = False
    blobs: int = 0  # centroids the detector reported (0 on a coast step)
    labeled: bool = False  # the frame carried detector LED ids


def process_model(dt: float) -> Model:
    """The default rover's coefficients on the node's chassis and integrator."""
    return Model(rover_platform().parameters(), dt, KINEMATIC, RK2)


def _kind(setup: Setup, t: float) -> str:
    if any(a <= t < b for a, b in setup.coast):
        return COAST
    if any(a <= t < b for a, b in setup.spike):
        return SPIKE
    return LOCKED


def _camera(truth: State, height_m: float) -> tuple[np.ndarray, np.ndarray]:
    pose = quad_model.Pose(
        np.array([truth.get("X"), truth.get("Y"), height_m]), np.eye(3), np.zeros(3), 0.0
    )
    return quad_model.camera(pose)


def _disturb(truth: State, dt: float, rng: np.random.Generator) -> State:
    values = truth.values.copy()
    for name, std in ekf.PROCESS_NOISE_STD.items():
        values[truth.index(name)] += rng.normal(0.0, std * math.sqrt(dt))
    return State(truth.names, values)


def _frame(  # noqa: PLR0913
    truth: State,
    camera: tuple[np.ndarray, np.ndarray],
    estimate: ekf.Estimate,
    setup: Setup,
    layout: np.ndarray,
    height: float,
    shift: np.ndarray,
    kind: str,
    rng: np.random.Generator,
) -> tuple[np.ndarray, list[int] | None, list[int], int | None]:
    """Centroids, the detector's LED ids (None when unlabeled), true sources, outlier index."""
    geometry = bore_camera()
    pred = predict_pixels(truth, layout, camera[0], camera[1], geometry, height)
    visible = [int(i) for i in np.flatnonzero(pred.in_image)]
    partial = len(visible) == len(layout) and rng.random() < setup.partial_probability
    if partial:
        keep = int(rng.integers(2, len(layout)))  # 2 or 3 of 4
        visible = sorted(int(i) for i in rng.choice(visible, size=keep, replace=False))
    blobs = [pred.pixels[i] + rng.normal(0.0, setup.centroid_std_px, 2) for i in visible]
    if kind == SPIKE:
        blobs = [b + shift for b in blobs]
    source = list(visible)
    outlier = None
    if rng.random() < setup.outlier_probability:
        draft = ekf.pixel_draft(estimate, layout, camera[0], camera[1], geometry, height)
        if not isinstance(draft, ekf.NoMeasurement):
            outlier = len(blobs)
            blobs.append(_outlier(draft.predicted_px, setup, rng))
            source.append(-1)
    labeled = not partial and len(visible) == len(layout) and (kind != SPIKE or setup.spike_labeled)
    led_ids = list(source) if labeled else None  # the detector labels a solved frame; -1 = extra
    return np.asarray(blobs, dtype=float).reshape(-1, 2), led_ids, source, outlier


def _outlier(predicted_px: np.ndarray, setup: Setup, rng: np.random.Generator) -> np.ndarray:
    """A false centroid whose distance to the NEAREST predicted LED is in the gate fraction range."""
    low, high = (f * setup.gate_px for f in setup.outlier_gate_fraction)
    for _ in range(1000):
        anchor = predicted_px[int(rng.integers(len(predicted_px)))]
        angle = rng.uniform(0.0, 2.0 * math.pi)
        point = anchor + rng.uniform(low, high) * np.array([math.cos(angle), math.sin(angle)])
        if low <= np.min(np.linalg.norm(predicted_px - point, axis=1)) <= high:
            return point
    raise RuntimeError("no outlier position fits the gate fraction range")


def start_estimate(
    process: Model, truth: State, setup: Setup, rng: np.random.Generator
) -> ekf.Estimate:
    """A pose fix: truth plus a draw from the initial std, the node's ``start``."""
    std = np.zeros(process.n)
    for name, s in zip(MOTION, setup.initial_std, strict=True):
        std[process.names.index(name)] = s
    mean = truth.values + rng.normal(0.0, 1.0, process.n) * std
    estimate = ekf.with_calibration(ekf.Estimate(process.names, mean, np.diag(std**2)))
    values = estimate.mean.copy()
    values[estimate.index("cam_sigma_px")] = setup.filter_sigma_px
    return ekf.Estimate(estimate.names, values, estimate.covariance)


def run(setup: Setup, seed: int) -> list[Row]:
    """One seeded sequence. The filter never reads truth after the start."""
    rng = np.random.default_rng(seed)
    process = process_model(setup.dt)
    platform = rover_platform()
    layout, height = platform.led_layout_body, platform.beacon_height_m
    profile = PROFILES[setup.profile]
    truth = process.initial()
    estimate = start_estimate(process, truth, setup, rng)
    geometry = bore_camera()
    shifts = {}
    rows = []
    for k in range(round(setup.duration_s / setup.dt)):
        t = (k + 1) * setup.dt
        command = profile.command(k * setup.dt)
        truth = process.step(truth, command)
        if setup.truth_noise:
            truth = _disturb(truth, setup.dt, rng)
        estimate = ekf.predict(estimate, command, process)
        kind = _kind(setup, t)
        update = {}
        if kind != COAST:
            window = next((w for w in setup.spike if w[0] <= t < w[1]), None)
            if window is not None and window not in shifts:
                angle = rng.uniform(0.0, 2.0 * math.pi)
                shifts[window] = rng.uniform(*setup.spike_px) * np.array(
                    [math.cos(angle), math.sin(angle)]
                )
            shift = shifts.get(window, np.zeros(2))
            camera = _camera(truth, setup.quad_height_m)
            blobs, led_ids, source, outlier = _frame(
                truth, camera, estimate, setup, layout, height, shift, kind, rng
            )
            update["blobs"] = len(blobs)
            update["outlier"] = outlier is not None
            draft = ekf.pixel_draft(estimate, layout, camera[0], camera[1], geometry, height)
            innov = ekf.pixel_innovation(estimate, blobs, draft, setup.gate_px, led_ids=led_ids)
            if innov is not None:
                predicted_led = [int(i) for i in draft.led_index]
                update["nis"] = consistency.nis(innov)
                update["nis_dof"] = int(innov.residual.size)
                update["pairs"] = len(innov.pairs)
                update["labeled"] = led_ids is not None
                update["wrong_pairs"] = sum(
                    1 for led, b in innov.pairs if source[b] != predicted_led[led]
                )
                update["outlier_paired"] = outlier is not None and any(
                    b == outlier for _, b in innov.pairs
                )
                estimate = ekf.apply(estimate, innov)
            else:
                update["labeled"] = led_ids is not None
        rows.append(_row(t, kind, command, truth, estimate, **update))
    return rows


def coast_from_truth(setup: Setup, seed: int) -> list[Row]:
    """Seed the filter at the true pose, then predict on RC only (no frames) for the duration."""
    rng = np.random.default_rng(seed)
    process = process_model(setup.dt)
    profile = PROFILES[setup.profile]
    truth = process.initial()
    estimate = start_estimate(process, truth, setup, rng)
    rows = []
    for k in range(round(setup.duration_s / setup.dt)):
        command = profile.command(k * setup.dt)
        truth = process.step(truth, command)
        if setup.truth_noise:
            truth = _disturb(truth, setup.dt, rng)
        estimate = ekf.predict(estimate, command, process)
        rows.append(_row((k + 1) * setup.dt, COAST, command, truth, estimate))
    return rows


def _row(
    t: float, kind: str, command: tuple, truth: State, estimate: ekf.Estimate, **update: object
) -> Row:
    i = [estimate.index(n) for n in MOTION]
    mean = estimate.mean[i]
    cov = estimate.covariance[np.ix_(i, i)]
    true = np.array([truth.get(n) for n in MOTION])
    nees = consistency.nees(MOTION, mean, cov, MOTION, true, MOTION)
    return Row(
        t=t,
        kind=kind,
        command=[float(c) for c in command],
        truth=true.tolist(),
        mean=mean.tolist(),
        std=np.sqrt(np.diag(cov)).tolist(),
        nees=nees,
        logdet=float(np.linalg.slogdet(cov)[1]),
        **update,
    )


def errors(rows: list[Row]) -> np.ndarray:
    """Estimate minus truth per step, heading wrapped. Shape (steps, 4)."""
    return np.array([consistency.state_error(MOTION, r.mean, r.truth) for r in rows])


def log_dir() -> Path:
    """Where the cases write their logs: ``$EVADER_TEST_LOG_DIR`` or sim/results/tests/track_coast."""
    return Path(os.environ.get(LOG_ENV, str(DEFAULT_LOG_DIR)))


def write_log(
    case: str,
    setup: Setup,
    seeds: list[int],
    runs: list[list[Row]],
    checks: dict,
) -> Path:
    """One JSON per case: setup, the checks the test asserted, and every seed's rows."""
    path = log_dir() / f"{case}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    body = {
        "case": case,
        "note": "Ideal-model check: truth is the filter's own model. Not the Gazebo or field rover.",
        "names": list(MOTION),
        "setup": asdict(setup),
        "checks": checks,
        "seeds": [
            {"seed": s, "rows": [asdict(r) for r in rows]}
            for s, rows in zip(seeds, runs, strict=True)
        ],
    }
    path.write_text(json.dumps(body, default=_json_default))
    return path


def _json_default(value: object) -> object:
    if isinstance(value, np.floating | np.integer):
        return value.item()
    raise TypeError(type(value).__name__)


def many(fn: Callable[[Setup, int], list[Row]], setup: Setup, seeds: list[int]) -> list[list[Row]]:
    """Run ``fn`` on every seed."""
    return [fn(setup, s) for s in seeds]
