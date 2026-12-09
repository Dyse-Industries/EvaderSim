"""Sweep: failed cases are kept, evader score still runs, each case gets its own STAMP."""

from __future__ import annotations

import os
from pathlib import Path

import pytest
import yaml

from evadersim_py import runtime, sweep

SIM_DIR = Path(__file__).resolve().parents[2]


@pytest.fixture
def cases(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> dict[str, list]:
    """Stub the per-case test and the evader call; record what each saw."""
    seen: dict[str, list] = {"stamps": [], "evader": [], "cases": []}
    codes = iter([3, 0, 0, 0, 0, 0, 0, 0])

    def fake_run_test(_sim_dir: Path, _procedure: str) -> int:
        stamp = f"stamp{len(seen['stamps'])}"
        assert "STAMP" not in os.environ
        os.environ["STAMP"] = stamp
        seen["stamps"].append(stamp)
        seen["cases"].append(os.environ["CASE"])
        assert os.environ["WORLD_FILE"] == f"/sim/assets/worlds/{os.environ['WORLD_NAME']}.sdf"
        return next(codes)

    def fake_run_evader(_sim_dir: Path, *args: str) -> int:
        seen["evader"].append(args)
        return 0

    monkeypatch.setattr(sweep, "run_test", fake_run_test)
    monkeypatch.setattr(sweep, "run_evader", fake_run_evader)
    monkeypatch.setattr(sweep, "STATUS_PATH", tmp_path / "sweep.status")
    # main() writes these into os.environ; record them so the test restores them.
    for key in (
        "TEST",
        "CASE",
        "SWEEP_SHAPE",
        "SWEEP_SIZE_M",
        "SWEEP_SPEED_MPS",
        "SWEEP_SEED",
        "ROVER_MODEL",
        "WORLD_FILE",
        "WORLD_NAME",
        "PYTHONPATH",
    ):
        if key in os.environ:
            monkeypatch.setenv(key, os.environ[key])
        else:
            monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("STAMP", "process-stamp")
    return seen


ARGS = ["--shapes", "rectangle", "--sizes", "medium", "--speeds", "nominal", "--seeds", "2"]


def test_failed_case_still_scores(cases: dict[str, list]) -> None:
    """A failed case is recorded, the sweep continues and evader score runs; exit is non-zero."""
    assert sweep.main(ARGS) == 1
    assert cases["stamps"] == ["stamp0", "stamp1"]
    assert cases["evader"] == [("score", "--root", runtime.ANALYSIS_ROOT)]
    status = sweep.STATUS_PATH.read_text(encoding="utf-8")
    assert "1/2 failed rover/air_ground/rectangle/medium/nominal s0" in status
    assert "2/2 ok rover/air_ground/rectangle/medium/nominal s1" in status
    assert status.rstrip().endswith("2/2 done (1 failed)")


def test_no_score_skips_evader_score(cases: dict[str, list]) -> None:
    """--no-score runs every case and leaves scoring to a later call."""
    assert sweep.main([*ARGS, "--no-score"]) == 1
    assert cases["evader"] == []
    status = sweep.STATUS_PATH.read_text(encoding="utf-8")
    assert status.rstrip().endswith("2/2 done (1 failed; score skipped)")


def test_overnight_loops_vehicles_then_worlds_then_paths(cases: dict[str, list]) -> None:
    """--overnight covers every rover model and world, vehicle outermost, paths innermost."""
    args = ["--shapes", "rectangle", "asterisk", "--sizes", "small", "--speeds", "slow"]
    sweep.main([*args, "--overnight", "--no-score"])
    assert cases["cases"] == [
        f"sweep_{rover}_{world}_{shape}_small_slow_s0"
        for rover in ("rover", "rover_heavy")
        for world in ("air_ground", "offroad_drive")
        for shape in ("rectangle", "asterisk")
    ]


def test_worlds_exist() -> None:
    """Every sweep world has a file whose world name is its stem."""
    for world in sweep.WORLDS:
        text = (SIM_DIR / "assets" / "worlds" / f"{world}.sdf").read_text(encoding="utf-8")
        assert f'<world name="{world}">' in text


def test_manifest_image_names_match_compose() -> None:
    """The env manifest looks up the images the companion, test and analysis services use."""
    services = yaml.safe_load((SIM_DIR / "compose.yaml").read_text(encoding="utf-8"))["services"]
    images = {services[name]["image"] for name in ("companion", "test", "analysis")}
    source = Path(runtime.__file__).read_text(encoding="utf-8")
    for image in images:
        assert f'"{image}"' in source
