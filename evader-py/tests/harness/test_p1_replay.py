"""P1 replay_folder contract and negative bag check."""

from __future__ import annotations

import json
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import pytest

DATA_DIR = Path(__file__).parent / "data"

REQUIRED = (
    "source.json",
    "params.json",
    "inputs.jsonl",
    "observations.jsonl",
    "estimates.jsonl",
    "truth.jsonl",
    "noise.json",
    "metrics.json",
)


def _load_json(path: Path) -> dict:
    return json.loads(path.read_text())


def _load_jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def _replay_folders(root: Path) -> list[Path]:
    return sorted(
        p
        for p in root.iterdir()
        if p.is_dir() and (p / "source.json").is_file() and (p / "estimates.jsonl").is_file()
    )


@pytest.mark.p1
def test_p1_replay_contract(harness_root: Path, require_path: Callable[[Path], Path]) -> None:
    """P1 replay contract."""
    root = require_path(harness_root)
    folders = _replay_folders(root)
    if not folders:
        require_path(root / "estimates.jsonl")
    for folder in folders:
        for name in REQUIRED:
            assert (folder / name).is_file(), f"{folder.name}: missing {name}"
        estimates = _load_jsonl(folder / "estimates.jsonl")
        inputs = _load_jsonl(folder / "inputs.jsonl")
        observations = _load_jsonl(folder / "observations.jsonl")
        t_est = [row["t"] for row in estimates]
        assert t_est == [row["t"] for row in inputs]
        assert t_est == [row["t"] for row in observations]
        noise = _load_json(folder / "noise.json")
        assert "centroid_std_px" in noise
        assert "n_residuals" in noise


@pytest.mark.p1
def test_p1_bad_bag_exits_nonzero(tmp_path: Path) -> None:
    """P1 bad bag exits nonzero."""
    bag = DATA_DIR / "bad.mcap"
    out = tmp_path / "out"
    result = subprocess.run(
        [sys.executable, "-m", "evader_py.host.analyze", str(bag), "--out", str(out)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 1
