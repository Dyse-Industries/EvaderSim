"""P3 MC simulate contract and seed determinism."""

from __future__ import annotations

import filecmp
import json
import subprocess
import sys
from collections import Counter
from collections.abc import Callable
from pathlib import Path

import pytest

from evader_py.host.pool import pool_replays
from evader_py.host.simulate import latin_hypercube, run_simulate

DATA_DIR = Path(__file__).parent / "data"
PLANTED_COHORT = "planted_fixture"


def _run(cmd: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, check=False, capture_output=True, text=True)


@pytest.mark.p3
def test_p3_mc_contract(harness_root: Path, require_path: Callable[[Path], Path]) -> None:
    """P3 mc contract under cohorts/<cohort_id>/mc/."""
    cohorts_dir = require_path(harness_root / "cohorts")
    mc_dirs = sorted(p for p in cohorts_dir.glob("*/mc") if p.is_dir())
    assert mc_dirs, f"no mc/ directories under {cohorts_dir}"

    for mdir in mc_dirs:
        require_path(mdir)
        run = json.loads(require_path(mdir / "run.json").read_text())
        summary = json.loads(require_path(mdir / "summary.json").read_text())
        n = int(run["draws"])
        assert summary["draws"] == n
        assert "cohort_id" in run
        width = max(2, len(str(n - 1)))
        for i in range(n):
            draw = mdir / f"draw_{i:0{width}d}"
            assert (draw / "draw.json").is_file()
            estimates = list(draw.glob("*/estimates.jsonl"))
            assert estimates, f"{draw.name}: missing estimates.jsonl"


@pytest.mark.p3
def test_p3_seed_determinism(tmp_path: Path) -> None:
    """Same --seed → byte-identical draw_XX/<replay_id>/estimates.jsonl across jobs.

    The noise seed comes from the base seed and the replay id only (not the draw), so this
    also holds the Latin hypercube points fixed for a given seed.
    """
    replay = DATA_DIR / "planted_replay"
    stamp = json.loads((replay / "source.json").read_text())["stamp"]
    cohorts = tmp_path / "cohorts"
    r1 = _run(
        [sys.executable, "-m", "evader_py.host.pool", str(replay), "--cohorts-out", str(cohorts)]
    )
    assert r1.returncode == 0, r1.stderr

    draws = 2
    outs: list[Path] = []
    for name, jobs in (("serial", "1"), ("parallel", "2"), ("parallel_again", "2")):
        # Each pass reuses the same cohorts tree; copy distributions into a fresh tree first.
        tree = tmp_path / name
        src = cohorts / PLANTED_COHORT / "distributions.json"
        dest = tree / PLANTED_COHORT
        dest.mkdir(parents=True)
        (dest / "distributions.json").write_text(src.read_text())
        result = _run(
            [
                sys.executable,
                "-m",
                "evader_py.host.simulate",
                str(replay),
                "--cohorts-out",
                str(tree),
                "--draws",
                str(draws),
                "--seed",
                "7",
                "--jobs",
                jobs,
            ]
        )
        assert result.returncode == 0, result.stderr
        outs.append(tree / PLANTED_COHORT / "mc")

    baseline = outs[0]
    compared = 0
    for other in outs[1:]:
        for i in range(draws):
            rel = Path(f"draw_{i:02d}") / stamp / "estimates.jsonl"
            a = baseline / rel
            b = other / rel
            assert a.is_file(), f"missing {rel} in serial run"
            assert b.is_file(), f"missing {rel} in {other.name}"
            assert filecmp.cmp(a, b, shallow=False), f"{rel} differs ({other.name} vs serial)"
            compared += 1
    assert compared == draws * (len(outs) - 1)


def _pooled_planted(tmp_path: Path) -> tuple[Path, Path, dict]:
    """Pool the planted replay; return (replay, cohorts root, distributions)."""
    replay = DATA_DIR / "planted_replay"
    cohorts = tmp_path / "cohorts"
    pool_replays([replay], cohorts)
    path = cohorts / PLANTED_COHORT / "distributions.json"
    return replay, cohorts, json.loads(path.read_text())


@pytest.mark.p3
def test_p3_identical_settings_give_identical_estimates(tmp_path: Path) -> None:
    """Every draw sees the same noise: two draws with the same settings match exactly."""
    replay, cohorts, dist = _pooled_planted(tmp_path)
    dist["search"] = {"cam_sigma_px": [dist["configured"]["cam_sigma_px"]]}
    (cohorts / PLANTED_COHORT / "distributions.json").write_text(json.dumps(dist))
    run_simulate([replay], cohorts, 2, seed=3, jobs=1)
    stamp = json.loads((replay / "source.json").read_text())["stamp"]
    mc = cohorts / PLANTED_COHORT / "mc"
    a = mc / "draw_00" / stamp / "estimates.jsonl"
    b = mc / "draw_01" / stamp / "estimates.jsonl"
    assert a.read_text() == b.read_text()


def test_latin_hypercube_covers_every_candidate_evenly() -> None:
    """20 draws over 5 candidates: each candidate 4 times in every dimension."""
    search = {"a": [1.0, 2.0, 3.0, 4.0, 5.0], "b": [0.1, 0.2, 0.3, 0.4, 0.5]}
    points = latin_hypercube(search, 20, seed=0)
    for key, candidates in search.items():
        counts = Counter(p[key] for p in points)
        assert set(counts) == set(candidates)
        assert set(counts.values()) == {4}
    assert points == latin_hypercube(search, 20, seed=0)


@pytest.mark.p3
def test_p3_realistic_world_records_its_assumptions(tmp_path: Path) -> None:
    """The realistic world runs and names what it could not measure."""
    replay, cohorts, _ = _pooled_planted(tmp_path)
    run_simulate([replay], cohorts, 2, seed=0, jobs=1, world="realistic")
    run = json.loads((cohorts / PLANTED_COHORT / "mc" / "run.json").read_text())
    assert run["world"] == "realistic"
    assert run["sample"] == "latin_hypercube"
    (assumptions,) = run["legacy_assumptions"].values()
    assert "restart_noise_from_initial_std_detector_pose_error_unmeasured" in assumptions
