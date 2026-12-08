"""P2 pool distributions contract, per-cohort pooling, and planted degraded-run placement."""

from __future__ import annotations

import json
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import pytest

from evader_py.host.analyze.bag_analyze_cli import build_descriptors_from_replay
from evader_py.host.descriptors import write_descriptors_dir
from evader_py.host.manifest import build_run_manifest
from evader_py.host.pool import PROCESS_NOISE_SEARCH_SCALES, pool_replays

INITIAL_STD_KEYS = (
    "initial_std_X",
    "initial_std_Y",
    "initial_std_phi",
    "initial_std_v",
)
PROCESS_NOISE_KEYS = (
    "process_noise_std_X",
    "process_noise_std_Y",
    "process_noise_std_phi",
    "process_noise_std_v",
)
HARDWARE_GEOMETRY_KEYS = (
    "steer_channel",
    "throttle_channel",
    "steer_rc",
    "throttle_rc",
    "steering_reversed_when_reversing",
    "camera_intrinsics",
    "led_positions_body_m",
)
ENTRY_KEYS = ("n", "mean", "std", "p50", "p95", "max", "samples")


def assert_distributions_contract(distributions: dict) -> None:
    """Three blocks: measured samples, one configured value per setting, search candidates."""
    assert set(distributions) == {"measured", "configured", "search"}
    measured = distributions["measured"]
    assert set(measured) == {"centroid_std_px"}
    for field in ENTRY_KEYS:
        assert field in measured["centroid_std_px"], f"centroid_std_px: missing {field}"
    configured = distributions["configured"]
    for key in (*INITIAL_STD_KEYS, *PROCESS_NOISE_KEYS, "cam_sigma_px", "gate_px"):
        assert isinstance(configured[key], float), key
    search = distributions["search"]
    assert set(search) == {*PROCESS_NOISE_KEYS, "cam_sigma_px"}
    for key in PROCESS_NOISE_KEYS:
        assert len(search[key]) == len(PROCESS_NOISE_SEARCH_SCALES)
        assert configured[key] in search[key]
    # The configured filter R is a candidate; the measured value never mixes into its samples.
    assert configured["cam_sigma_px"] in search["cam_sigma_px"]
    for block in distributions.values():
        for key in HARDWARE_GEOMETRY_KEYS:
            assert key not in block


@pytest.mark.p2
def test_p2_distributions_contract(
    harness_root: Path, require_path: Callable[[Path], Path]
) -> None:
    """P2 distributions contract under cohorts/<cohort_id>/distributions.json."""
    cohorts_dir = require_path(harness_root / "cohorts")
    dist_paths = sorted(cohorts_dir.glob("*/distributions.json"))
    assert dist_paths, f"no distributions.json under {cohorts_dir}"
    for path in dist_paths:
        assert_distributions_contract(json.loads(require_path(path).read_text()))


@pytest.mark.p2
def test_p2_planted_replay_meets_contract(tmp_path: Path) -> None:
    """Pooling the planted replay writes the three-block distributions."""
    out = tmp_path / "cohorts"
    pool_replays([Path(__file__).parent / "data" / "planted_replay"], out)
    paths = list(out.glob("*/distributions.json"))
    assert len(paths) == 1
    assert_distributions_contract(json.loads(paths[0].read_text()))


@pytest.mark.p2
def test_p2_empty_cohort_exits_nonzero(tmp_path: Path) -> None:
    """P2 empty cohort exits nonzero."""
    empty = tmp_path / "empty"
    empty.mkdir()
    out = tmp_path / "cohorts"
    result = subprocess.run(
        [sys.executable, "-m", "evader_py.host.pool", str(empty), "--cohorts-out", str(out)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert result.returncode != 0
    assert not list(out.glob("*/distributions.json"))


def _make_structured_run(
    root: Path,
    run_id: str,
    *,
    env_sw: dict,
    centroid_std_px: float,
    position_rmse_m: float,
) -> Path:
    rdir = root / "runs" / run_id
    rdir.mkdir(parents=True, exist_ok=True)
    params = {
        "process_dt_s": 0.0333333333,
        "beacon_height_m": 0.13,
        "gate_px": 12.0,
        "initial_std": [0.05, 0.05, 0.02, 0.5],
        "lost_after_s": 5.0,
        "cam_sigma_px": 0.3,
        "process_noise_std": {"X": 0.02, "Y": 0.02, "phi": 0.02, "v": 0.2},
        "steer_channel": 1,
        "throttle_channel": 3,
        "steer_rc": [1100, 1500, 1900, 30],
        "throttle_rc": [1100, 1500, 1900, 30],
        "steering_reversed_when_reversing": True,
    }
    descs = build_descriptors_from_replay(params, noise={"centroid_std_px": centroid_std_px})
    write_descriptors_dir(rdir / "models", descs)
    manifest = build_run_manifest(run_id, descs, env_sw=env_sw)
    (rdir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    (rdir / "stats" / "models").mkdir(parents=True, exist_ok=True)
    (rdir / "stats" / "models" / "detector.json").write_text(
        json.dumps(
            {
                "name": "detector",
                "base": descs["detector"]["base"],
                "params": descs["detector"]["params"],
                "noise": descs["detector"]["noise"],
                "metrics": {"centroid_residual_std_px": centroid_std_px},
            },
            indent=2,
        )
        + "\n"
    )
    (rdir / "stats" / "mission.json").write_text(
        json.dumps(
            {
                "run_id": run_id,
                "scenario": {},
                "metrics": {"position_rmse_m": position_rmse_m},
            },
            indent=2,
        )
        + "\n"
    )
    return rdir


@pytest.mark.p2
def test_p2_planted_degraded_run_lands_at_tail_of_placement(tmp_path: Path) -> None:
    """Negative control: a planted degraded run ranks at the tail of run_placement.json."""
    env_sw = {
        "env": {"world_file": "air_ground.sdf"},
        "sw": {"git_commit": "abc123", "git_dirty": False},
    }
    # Detector noise is identical across runs so they share one cohort_id; mission RMSE degrades.
    nominal_runs = [
        _make_structured_run(
            tmp_path,
            f"run_{i}",
            env_sw=env_sw,
            centroid_std_px=0.5,
            position_rmse_m=0.10 + 0.01 * i,
        )
        for i in range(4)
    ]
    degraded = _make_structured_run(
        tmp_path, "run_degraded", env_sw=env_sw, centroid_std_px=0.5, position_rmse_m=2.50
    )

    cohorts_out = tmp_path / "cohorts"
    pool_replays([*nominal_runs, degraded], cohorts_out)

    index = json.loads((tmp_path / "index.json").read_text())
    assert len(index["cohorts"]) == 1
    cohort_dirs = [p for p in cohorts_out.iterdir() if p.is_dir()]
    assert len(cohort_dirs) == 1
    cdir = cohort_dirs[0]
    assert (cdir / "models" / "detector.json").is_file()
    assert (cdir / "stats" / "models" / "detector.json").is_file()
    assert (cdir / "stats" / "mission.json").is_file()
    assert (cdir / "distributions.json").is_file()

    placement = json.loads((cdir / "run_placement.json").read_text())
    deg = placement["runs"]["run_degraded"]["mission.position_rmse_m"]
    nom = placement["runs"]["run_0"]["mission.position_rmse_m"]
    assert deg["percentile_rank"] == pytest.approx(1.0)
    assert deg["delta_from_median"] > 2.0
    assert deg["robust_z"] > 10.0
    assert deg["robust_z"] > nom["robust_z"]
