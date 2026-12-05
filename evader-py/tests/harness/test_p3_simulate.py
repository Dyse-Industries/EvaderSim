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


def _run(cmd: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, check=False, capture_output=True, text=True)


@pytest.mark.p3
def test_p3_mc_contract(harness_root: Path, require_path: Callable[[Path], Path]) -> None:
    """P3 mc contract."""
    mc = require_path(harness_root / "mc_latest")
    run = json.loads(require_path(mc / "run.json").read_text())
    summary = json.loads(require_path(mc / "summary.json").read_text())
    n = int(run["draws"])
    assert summary["draws"] == n
    width = max(2, len(str(n - 1)))
    for i in range(n):
        draw = mc / f"draw_{i:0{width}d}"
        assert (draw / "draw.json").is_file()
        estimates = list(draw.glob("*/estimates.jsonl"))
        assert estimates, f"{draw.name}: missing estimates.jsonl"


@pytest.mark.p3
def test_p3_seed_determinism(tmp_path: Path) -> None:
    """Same --seed → byte-identical draw_XX/<replay_id>/estimates.jsonl."""
    replay = DATA_DIR / "planted_replay"
    stamp = json.loads((replay / "source.json").read_text())["stamp"]
    pool = tmp_path / "pool"
    r1 = _run([sys.executable, "-m", "evader_py.host.pool", str(replay), "--out", str(pool)])
    assert r1.returncode == 0, r1.stderr

    draws = 2
    outs = []
    for name in ("a", "b"):
        out = tmp_path / name
        result = _run(
            [
                sys.executable,
                "-m",
                "evader_py.host.simulate",
                str(replay),
                "--pool",
                str(pool),
                "--draws",
                str(draws),
                "--seed",
                "7",
                "--out",
                str(out),
            ]
        )
        assert result.returncode == 0, result.stderr
        outs.append(out)

    left, right = outs
    compared = 0
    for i in range(draws):
        rel = Path(f"draw_{i:02d}") / stamp / "estimates.jsonl"
        a = left / rel
        b = right / rel
        assert a.is_file(), f"missing {rel} in first run"
        assert b.is_file(), f"missing {rel} in second run"
        assert filecmp.cmp(a, b, shallow=False), f"{rel} differs across same-seed runs"
        compared += 1
    assert compared == draws
