"""P3 MC simulate contract and seed determinism."""

from __future__ import annotations

import filecmp
import json
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import pytest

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
    """Same --seed → byte-identical draw_XX/<replay_id>/estimates.jsonl across jobs."""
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
