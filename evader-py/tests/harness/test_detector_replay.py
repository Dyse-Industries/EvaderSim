"""Before/after detector checks on pursuit-tilt P1 sim replay folders.

Re-runs ``detect_leds`` → ``solve_beacon`` (the same functions the ROS node
calls) on frames synthesized from truth + bag camera pose. When a companion
bag includes ``image_raw``, also re-detects on the recorded IR and compares
to the bag's published observations.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from evader_py.estimation import beacon
from evader_py.estimation.measurement import beacon_pose, predict_pixels
from evader_py.estimation.process import State
from evader_py.estimation.scenes import SIM_LED_LAYOUT_BODY, SIM_LED_TRIANGLES, bore_camera
from evader_py.geom.geometry import CameraGeometry

# Bring-up detector defaults (beacon_detector node).
THRESHOLD = 200
MIN_AREA = 1
MAX_AREA = 400
LIMITS = beacon.SolveLimits(gate_px=3.0, max_rms_px=1.0, min_matched=4, max_blobs=12)

# Synthetic full-pipeline recovery on in-view P1 frames.
PASS_SOLVE_FRACTION = 0.95
PASS_RMS_PX = 1.0
PASS_CENTROID_ERR_PX = 0.5
PASS_POSE_ERR_M = 1.0
# Live bag observations vs truth projection. gate_px=5 is the association
# budget; hard sessions can sit a little over it. Catastrophic residuals fail.
PASS_BAG_RESIDUAL_GOOD_PX = 5.0
PASS_BAG_RESIDUAL_MAX_PX = 8.0
# Bag-image redetect agreement with published centroids (when images exist).
PASS_IMAGE_AGREE_PX = 2.0


def _load_json(path: Path) -> dict:
    return json.loads(path.read_text())


def _load_jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def _replay_folders(root: Path) -> list[Path]:
    return sorted(
        p
        for p in root.iterdir()
        if p.is_dir()
        and (p / "inputs.jsonl").is_file()
        and (p / "observations.jsonl").is_file()
        and (p / "truth.jsonl").is_file()
        and (p / "params.json").is_file()
        and not p.name.startswith("analysis_")
        and p.name
        not in {
            "mc_latest",
            "grade_latest",
            "pool_latest",
            "planted_replay",
        }
    )


def _geometry(params: dict) -> CameraGeometry:
    intr = params["camera_intrinsics"]
    base = bore_camera()
    return replace(
        base,
        f_px=float(intr["fx"]),
        cx=float(intr["cx"]),
        cy=float(intr["cy"]),
    )


def _render_leds(points_uv: np.ndarray, width: int, height: int, sigma: float = 1.2) -> np.ndarray:
    """Render Gaussian LED blobs into a mono image."""
    img = np.zeros((height, width), np.float64)
    rad = math.ceil(3.0 * sigma)
    peak = 255.0
    for u, v in np.asarray(points_uv, float).reshape(-1, 2):
        x0 = math.floor(u) - rad
        y0 = math.floor(v) - rad
        x1 = math.ceil(u) + rad
        y1 = math.ceil(v) + rad
        xs = np.arange(max(0, x0), min(width, x1 + 1))
        ys = np.arange(max(0, y0), min(height, y1 + 1))
        if xs.size == 0 or ys.size == 0:
            continue
        xx, yy = np.meshgrid(xs, ys)
        img[np.ix_(ys, xs)] += peak * np.exp(-((xx - u) ** 2 + (yy - v) ** 2) / (2.0 * sigma**2))
    return np.clip(img, 0, 255).astype(np.uint8)


def _detect(img: np.ndarray, K: np.ndarray, dist: np.ndarray) -> tuple:
    """Detect LED centroids and solve the beacon pose."""
    pts = beacon.detect_leds(img, THRESHOLD, MIN_AREA, MAX_AREA)
    return pts, beacon.solve_beacon(pts, SIM_LED_LAYOUT_BODY, K, dist, SIM_LED_TRIANGLES, LIMITS)


def _nearest_residual(truth_px: np.ndarray, measured: np.ndarray) -> float:
    if len(truth_px) == 0 or len(measured) == 0:
        return math.nan
    d = np.linalg.norm(truth_px[:, None, :] - measured[None, :, :], axis=2)
    return float(np.median(d.min(axis=1)))


def _score_folder(folder: Path) -> dict[str, float]:
    params = _load_json(folder / "params.json")
    inputs = _load_jsonl(folder / "inputs.jsonl")
    observations = _load_jsonl(folder / "observations.jsonl")
    truth = _load_jsonl(folder / "truth.jsonl")
    truth_by_t = {round(float(row["t"]), 6): row for row in truth}
    geom = _geometry(params)
    K = geom.matrix()
    dist = np.zeros(5)
    height_m = float(params["beacon_height_m"])

    eligible = 0
    solved = 0
    rms: list[float] = []
    centroid_err: list[float] = []
    pose_err: list[float] = []
    bag_residual: list[float] = []
    bag_with_centroids = 0

    for inp, obs in zip(inputs, observations, strict=False):
        t = round(float(inp["t"]), 6)
        row = truth_by_t.get(t)
        if row is None:
            continue
        state = State(tuple(row["names"]), np.asarray(row["state"], float))
        cam_p = np.asarray(inp["camera_position_m"], float)
        R = np.asarray(inp["camera_rotation_3x3"], float).reshape(3, 3)
        pred = predict_pixels(state, SIM_LED_LAYOUT_BODY, cam_p, R, geom, height_m)
        if int(pred.in_image.sum()) < LIMITS.min_matched:
            continue
        eligible += 1
        truth_px = pred.pixels[pred.in_image]
        img = _render_leds(truth_px, geom.width, geom.height)
        pts, sol = _detect(img, K, dist)
        centroid_err.append(_nearest_residual(truth_px, pts))
        centroids = obs.get("centroids") or []
        if centroids:
            bag_with_centroids += 1
            bag_residual.append(_nearest_residual(truth_px, np.asarray(centroids, float)))
        if sol is None:
            continue
        solved += 1
        R_hat, t_hat, _ids, rms_px = sol
        rms.append(float(rms_px))
        true_pose = beacon_pose(state, cam_p, R, height_m)
        pose_err.append(float(np.linalg.norm(t_hat - true_pose[:3])))
        _ = R_hat  # rotation checked via RMS + translation; tilt is weakly observed at range

    return {
        "eligible": float(eligible),
        "solve_fraction": solved / max(eligible, 1),
        "rms_p95_px": float(np.percentile(rms, 95)) if rms else math.nan,
        "centroid_err_p95_px": (
            float(np.percentile(centroid_err, 95)) if centroid_err else math.nan
        ),
        "pose_err_p95_m": float(np.percentile(pose_err, 95)) if pose_err else math.nan,
        "bag_residual_median_px": (float(np.median(bag_residual)) if bag_residual else math.nan),
        "bag_centroid_fraction": bag_with_centroids / max(eligible, 1),
    }


@pytest.mark.p1
def test_detector_blank_image_is_negative_control() -> None:
    """Blank IR must not invent a beacon pose."""
    geom = bore_camera()
    img = np.zeros((geom.height, geom.width), np.uint8)
    pts, sol = _detect(img, geom.matrix(), np.zeros(5))
    assert pts.shape == (0, 2)
    assert sol is None


@pytest.mark.p1
def test_detector_recovers_synthetic_replay_frames(
    harness_root: Path, require_path: Callable[[Path], Path]
) -> None:
    """On P1 folders, truth-projected LEDs → render → detect → solve recovers the beacon."""
    root = require_path(Path(harness_root))
    folders = _replay_folders(root)
    if not folders:
        pytest.skip(f"no P1 replay folders under {root}")

    checked = 0
    for folder in folders:
        score = _score_folder(folder)
        if score["eligible"] < 20:
            continue
        assert score["solve_fraction"] >= PASS_SOLVE_FRACTION, (folder.name, score)
        assert score["rms_p95_px"] <= PASS_RMS_PX, (folder.name, score)
        assert score["centroid_err_p95_px"] <= PASS_CENTROID_ERR_PX, (folder.name, score)
        assert score["pose_err_p95_m"] <= PASS_POSE_ERR_M, (folder.name, score)
        checked += 1

    assert checked >= 1, "no P1 folder had enough in-view frames for detector replay"


@pytest.mark.p1
def test_bag_observations_near_truth_projection(
    harness_root: Path, require_path: Callable[[Path], Path]
) -> None:
    """Published bag centroids must stay near the truth projection on in-view frames.

    This is the data the estimator / stabilizer / FPV consume. A median residual
    beyond ``gate_px`` stresses association; residuals past the hard cap mean the
    live detector output is not usable as measurement input.
    """
    root = require_path(Path(harness_root))
    folders = _replay_folders(root)
    if not folders:
        pytest.skip(f"no P1 replay folders under {root}")

    checked = 0
    good = 0
    for folder in folders:
        score = _score_folder(folder)
        if score["eligible"] < 20 or score["bag_centroid_fraction"] < 0.5:
            continue
        assert score["bag_residual_median_px"] <= PASS_BAG_RESIDUAL_MAX_PX, (
            folder.name,
            score,
        )
        if score["bag_residual_median_px"] <= PASS_BAG_RESIDUAL_GOOD_PX:
            good += 1
        checked += 1

    assert checked >= 1, "no P1 folder had bag centroids to score against truth"
    assert good >= 1, "no P1 folder had bag centroids inside the association gate"


def _companion_bags(results_root: Path) -> list[Path]:
    if not results_root.is_dir():
        return []
    return sorted(results_root.glob("**/companion/**/*.mcap"))


def _bag_has_images(path: Path) -> bool:
    try:
        from mcap.reader import make_reader
    except ImportError:
        return False
    try:
        with path.open("rb") as handle:
            reader = make_reader(handle)
            summary = reader.get_summary()
    except Exception:
        return False
    if summary is None:
        return False
    return any("image_raw" in ch.topic for ch in summary.channels.values())


@pytest.mark.p1
def test_detector_on_bag_images_when_present(
    harness_root: Path, require_path: Callable[[Path], Path]
) -> None:
    """When bags record ``image_raw``, re-detect and agree with published observations."""
    # harness_root is sim/results/analysis; bags live under sim/results/.
    analysis = require_path(Path(harness_root))
    results = analysis.parent if analysis.name == "analysis" else analysis
    bags = [p for p in _companion_bags(results) if _bag_has_images(p)]
    if not bags:
        pytest.skip(f"no companion bags with image_raw under {results}")

    from evader_py.host.analyze.bag import iter_mcap_images, open_record

    checked = 0
    for bag in bags:
        record = open_record(bag)
        if record["camera"] is None or not record["obs"]:
            continue
        cam = record["camera"]
        K = np.array([[cam["fx"], 0.0, cam["cx"]], [0.0, cam["fy"], cam["cy"]], [0.0, 0.0, 1.0]])
        dist = np.zeros(5)
        obs_by_ns = {int(row["t_ns"]): row for row in record["obs"]}
        agree: list[float] = []
        n_frames = 0
        for stamp_ns, img in iter_mcap_images(bag, "/uav/bore_ir/image_raw"):
            row = obs_by_ns.get(int(stamp_ns))
            if row is None or not row.get("centroids"):
                continue
            n_frames += 1
            pts, _sol = _detect(img, K, dist)
            agree.append(_nearest_residual(np.asarray(row["centroids"], float), pts))
            if n_frames >= 200:
                break
        if n_frames < 20:
            continue
        median = float(np.median(agree))
        assert median <= PASS_IMAGE_AGREE_PX, (bag.name, median, n_frames)
        checked += 1

    assert checked >= 1, "no image bag had enough stamped frames with observations"
