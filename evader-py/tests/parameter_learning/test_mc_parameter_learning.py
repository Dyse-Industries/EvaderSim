"""Offline tests: the MC step (P3 simulate -> P4 grade) selects the expected filter setting.

The grade step selects a filter setting among searched candidates; it does not learn a
parameter value. The close-candidate scenario says what resolution that selection has.

Each scenario is defined solely by a ``ScenarioSpec`` constant passed to one generic
``run_scenario`` runner. No runner logic branches on scenario identity.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import pytest

from evader_py.estimation.car_dynamics import car_descriptor
from evader_py.estimation.defaults import SIM_LED_LAYOUT_BODY, bore_camera, example_parameters
from evader_py.geom.pinhole_frames import beacon_descriptor, camera_descriptor
from evader_py.host.descriptors import write_descriptors_dir
from evader_py.host.grade import grade_mc
from evader_py.host.manifest import build_run_manifest
from evader_py.host.simulate import run_simulate

CANDIDATE_CAM_SIGMA_PX: tuple[float, ...] = (0.1, 5.0, 100.0)
FIXED_Q_XY = 0.05
CAMERA_HEIGHT_M = 2.25
BEACON_HEIGHT_M = 0.13
CAMERA_ROT_NADIR_FLAT: list[float] = [
    1.0,
    0.0,
    0.0,
    0.0,
    -1.0,
    0.0,
    0.0,
    0.0,
    -1.0,
]


@dataclass(frozen=True)
class ScenarioSpec:
    """Pure-data specification for one offline parameter-learning scenario."""

    name: str
    n_steps: int
    dt_s: float
    truth_vel_mps: tuple[float, float]
    centroid_std_px: float
    candidate_cam_sigma_px: tuple[float, ...]
    expected_cam_sigma_px: float
    draws: int
    seed: int


SCENARIOS: tuple[ScenarioSpec, ...] = (
    ScenarioSpec(
        name="trust_model_noisy_camera",
        n_steps=20,
        dt_s=0.1,
        truth_vel_mps=(0.0, 0.0),
        centroid_std_px=25.0,
        candidate_cam_sigma_px=CANDIDATE_CAM_SIGMA_PX,
        expected_cam_sigma_px=100.0,
        draws=18,
        seed=0,
    ),
    ScenarioSpec(
        name="trust_camera_unmodeled_motion",
        n_steps=20,
        dt_s=0.1,
        truth_vel_mps=(2.0, 0.0),
        centroid_std_px=0.05,
        candidate_cam_sigma_px=CANDIDATE_CAM_SIGMA_PX,
        expected_cam_sigma_px=0.1,
        draws=18,
        seed=0,
    ),
    ScenarioSpec(
        name="balanced_motion_and_noise",
        n_steps=20,
        dt_s=0.1,
        truth_vel_mps=(0.4, 0.0),
        centroid_std_px=5.0,
        candidate_cam_sigma_px=CANDIDATE_CAM_SIGMA_PX,
        expected_cam_sigma_px=5.0,
        draws=18,
        seed=0,
    ),
)


def _write_jsonl(path: Path, rows: list[dict[str, Any]]) -> None:
    """Write ``rows`` as newline-delimited JSON."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")


def _dist_entry(samples: tuple[float, ...]) -> dict[str, Any]:
    """Build one minimal P2 measured entry from ``samples``."""
    return {
        "n": len(samples),
        "p50": float(sorted(samples)[len(samples) // 2]),
        "samples": list(samples),
    }


def _build_replay_dir(spec: ScenarioSpec, replay_dir: Path) -> None:
    """Generate a synthetic structured replay directory purely from ``spec``."""
    cam = bore_camera()
    descriptors = {
        "car": car_descriptor(example_parameters(), dt_s=spec.dt_s),
        "camera": camera_descriptor(cam),
        "beacon": beacon_descriptor(BEACON_HEIGHT_M, SIM_LED_LAYOUT_BODY),
    }
    write_descriptors_dir(replay_dir / "models", descriptors)
    manifest = build_run_manifest(
        spec.name,
        descriptors,
        env_sw={"env": {"scenario": spec.name}, "sw": {"git_commit": "offline"}},
    )
    (replay_dir / "manifest.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )

    inputs: list[dict[str, Any]] = []
    observations: list[dict[str, Any]] = []
    truth: list[dict[str, Any]] = []
    vx, vy = spec.truth_vel_mps
    for step in range(spec.n_steps):
        t = round(step * spec.dt_s, 6)
        x = vx * t
        y = vy * t
        inputs.append(
            {
                "t": t,
                "command": [0.0, 0.0],
                "camera_position_m": [x, y, CAMERA_HEIGHT_M],
                "camera_rotation_3x3": CAMERA_ROT_NADIR_FLAT,
            }
        )
        observations.append({"t": t, "centroids": [], "led_ids": [0, 1, 2, 3]})
        truth.append({"t": t, "names": ["X", "Y", "phi"], "state": [x, y, 0.0]})

    series = replay_dir / "series"
    _write_jsonl(series / "inputs.jsonl", inputs)
    _write_jsonl(series / "observations.jsonl", observations)
    _write_jsonl(series / "truth.jsonl", truth)


def _build_cohort_distributions(spec: ScenarioSpec, cohort_dir: Path) -> None:
    """Write a P2 ``distributions.json`` under ``cohort_dir`` whose only search is cam_sigma."""
    cohort_dir.mkdir(parents=True, exist_ok=True)
    configured = {
        "process_dt_s": spec.dt_s,
        "beacon_height_m": BEACON_HEIGHT_M,
        "gate_px": 200.0,
        "lost_after_s": 10.0,
        "cam_sigma_px": spec.candidate_cam_sigma_px[0],
        "initial_std_X": 0.02,
        "initial_std_Y": 0.02,
        "initial_std_phi": 0.01,
        "initial_std_v": 0.05,
        "process_noise_std_X": FIXED_Q_XY,
        "process_noise_std_Y": FIXED_Q_XY,
        "process_noise_std_phi": 0.01,
        "process_noise_std_v": 0.05,
    }
    distributions = {
        "measured": {"centroid_std_px": _dist_entry((spec.centroid_std_px,))},
        "configured": configured,
        "search": {"cam_sigma_px": [float(v) for v in spec.candidate_cam_sigma_px]},
    }
    (cohort_dir / "distributions.json").write_text(
        json.dumps(distributions, indent=2) + "\n", encoding="utf-8"
    )


def run_scenario(spec: ScenarioSpec, root: Path) -> dict[str, Any]:
    """Run one offline P3->P4 parameter-learning scenario from ``spec`` and return the verdict."""
    replay_dir = root / "replay"
    cohorts_dir = root / "cohorts"
    _build_replay_dir(spec, replay_dir)
    cohort_id = json.loads((replay_dir / "manifest.json").read_text(encoding="utf-8"))["cohort_id"]
    _build_cohort_distributions(spec, cohorts_dir / cohort_id)
    run_simulate([replay_dir], cohorts_dir, spec.draws, seed=spec.seed, jobs=1)
    result = grade_mc([replay_dir], cohorts_dir)
    return next(iter(result["cohorts"].values()))


@pytest.fixture(scope="module")
def scenario_verdicts(tmp_path_factory: pytest.TempPathFactory) -> dict[str, dict[str, Any]]:
    """Run each scenario once per test module and cache its P4 verdict."""
    base = tmp_path_factory.mktemp("parameter_learning")
    return {spec.name: run_scenario(spec, base / spec.name) for spec in SCENARIOS}


@pytest.mark.parametrize("spec", SCENARIOS, ids=lambda s: s.name)
def test_mc_selects_expected_parameter_set(
    spec: ScenarioSpec, scenario_verdicts: dict[str, dict[str, Any]]
) -> None:
    """P4's selected draw has the expected filter setting (cam_sigma_px)."""
    verdict = scenario_verdicts[spec.name]
    best = verdict["scored_draws"][0]
    worst = verdict["scored_draws"][-1]

    assert best["params"]["cam_sigma_px"] == pytest.approx(spec.expected_cam_sigma_px)
    # Every draw sees the same noise, so the spread is the settings' effect alone. It can be
    # small (about 13% in the noisy-camera scenario); there the NEES band decides.
    assert worst["mean_position_rmse_m"] > best["mean_position_rmse_m"]


def test_mc_selected_parameter_sets_are_distinct(
    scenario_verdicts: dict[str, dict[str, Any]],
) -> None:
    """The three wide-candidate scenarios select three distinct filter settings."""
    winners = [
        float(scenario_verdicts[spec.name]["scored_draws"][0]["params"]["cam_sigma_px"])
        for spec in SCENARIOS
    ]
    assert len(set(winners)) == len(SCENARIOS)


# Resolution: candidates 0.3, 0.5 and 1.0 px around a true centroid noise of 0.5 px, on the
# same 20-frame static replay. Position RMSE cannot tell these apart (all within 5% of each
# other), so at a factor-of-two spacing the selected setting says nothing about the true
# noise; only the NEES band separates them. Settings need to differ by more than this, or
# replays need to be longer and moving, before a selection means something.
CLOSE_CANDIDATES = ScenarioSpec(
    name="close_candidates_resolution",
    n_steps=20,
    dt_s=0.1,
    truth_vel_mps=(0.0, 0.0),
    centroid_std_px=0.5,
    candidate_cam_sigma_px=(0.3, 0.5, 1.0),
    expected_cam_sigma_px=0.5,
    draws=18,
    seed=0,
)


def test_close_candidates_are_not_resolved_by_rmse(tmp_path: Path) -> None:
    """Close candidates give position RMSE within 5%: the resolution limit of this replay."""
    verdict = run_scenario(CLOSE_CANDIDATES, tmp_path)
    by_setting: dict[float, float] = {}
    for row in verdict["scored_draws"]:
        by_setting.setdefault(float(row["params"]["cam_sigma_px"]), row["mean_position_rmse_m"])
    assert set(by_setting) == set(CLOSE_CANDIDATES.candidate_cam_sigma_px)
    lo, hi = min(by_setting.values()), max(by_setting.values())
    assert hi <= lo * 1.05, by_setting
