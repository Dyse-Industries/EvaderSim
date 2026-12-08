"""Cohort sweep: failed cases are kept, P2-P4 still runs, each case gets its own STAMP."""

from __future__ import annotations

import os
import sys
import types
from pathlib import Path

import pytest
import yaml

from evadersim_py import cohort, runtime

SIM_DIR = Path(__file__).resolve().parents[2]


@pytest.fixture
def sweep(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> dict[str, list]:
    """Stub the per-case test and the P2-P4 pass; record what each saw."""
    seen: dict[str, list] = {"stamps": [], "postrun": []}
    codes = iter([3, 0])

    def fake_run_test(_sim_dir: Path, _procedure: str) -> int:
        stamp = f"stamp{len(seen['stamps'])}"
        assert "STAMP" not in os.environ
        os.environ["STAMP"] = stamp
        seen["stamps"].append(stamp)
        return next(codes)

    postrun = types.ModuleType("evader_py.host.postrun")
    postrun.run_postrun = lambda root, stages: seen["postrun"].append(stages)
    monkeypatch.setitem(sys.modules, "evader_py.host.postrun", postrun)
    monkeypatch.setattr(cohort, "run_test", fake_run_test)
    monkeypatch.setattr(cohort, "STATUS_PATH", tmp_path / "cohort.status")
    # main() writes these into os.environ; record them so the test restores them.
    for key in cohort_env_keys():
        if key in os.environ:
            monkeypatch.setenv(key, os.environ[key])
        else:
            monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("STAMP", "process-stamp")
    return seen


def cohort_env_keys() -> tuple[str, ...]:
    """Environment keys a cohort case sets."""
    return (
        "TEST",
        "CASE",
        "COHORT_SHAPE",
        "COHORT_SIZE_M",
        "COHORT_SPEED_MPS",
        "COHORT_SEED",
        "ROVER_MODEL",
        "PYTHONPATH",
    )


ARGS = ["--shapes", "rectangle", "--sizes", "medium", "--speeds", "nominal", "--seeds", "2"]


def test_failed_case_still_runs_p2_p4(sweep: dict[str, list]) -> None:
    """A failed case is recorded, the sweep continues and P2-P4 runs; exit is non-zero."""
    assert cohort.main(ARGS) == 1
    assert sweep["stamps"] == ["stamp0", "stamp1"]
    assert sweep["postrun"] == ["p2-p4"]
    status = cohort.STATUS_PATH.read_text(encoding="utf-8")
    assert "1/2 failed rectangle/medium/nominal s0" in status
    assert "2/2 ok rectangle/medium/nominal s1" in status
    assert status.rstrip().endswith("2/2 done (1 failed)")


def test_no_postrun_skips_p2_p4(sweep: dict[str, list]) -> None:
    """--no-postrun runs every case and leaves P2-P4 to a later pass."""
    assert cohort.main([*ARGS, "--no-postrun"]) == 1
    assert sweep["postrun"] == []
    status = cohort.STATUS_PATH.read_text(encoding="utf-8")
    assert status.rstrip().endswith("2/2 done (1 failed; p2-p4 skipped)")


def test_manifest_image_names_match_compose() -> None:
    """The env manifest looks up the images the companion, test and analysis services use."""
    services = yaml.safe_load((SIM_DIR / "compose.yaml").read_text(encoding="utf-8"))["services"]
    images = {services[name]["image"] for name in ("companion", "test", "analysis")}
    source = Path(runtime.__file__).read_text(encoding="utf-8")
    for image in images:
        assert f'"{image}"' in source
