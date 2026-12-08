"""P1 replay_folder contract (structured layout + legacy fallback) and negative bag check."""

from __future__ import annotations

import json
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import pytest

from evader_py.host.analyze.replay_folder_writer import series_file, write_replay_folder
from evader_py.host.descriptors import COMPONENT_NAMES

DATA_DIR = Path(__file__).parent / "data"


def _load_json(path: Path) -> dict:
    return json.loads(path.read_text())


def _load_jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def _replay_folders(root: Path) -> list[Path]:
    search = root / "runs" if (root / "runs").is_dir() else root
    return sorted(
        p
        for p in search.iterdir()
        if p.is_dir()
        and not (p / "quarantine.json").is_file()
        and ((p / "manifest.json").is_file() or (p / "source.json").is_file())
        and series_file(p, "estimates.jsonl").is_file()
    )


@pytest.mark.p1
def test_p1_replay_contract(harness_root: Path, require_path: Callable[[Path], Path]) -> None:
    """P1 replay contract: series alignment, non-empty model descriptors and model/mission stats."""
    root = require_path(harness_root)
    folders = _replay_folders(root)
    if not folders:
        require_path(root / "estimates.jsonl")
    for folder in folders:
        estimates = _load_jsonl(series_file(folder, "estimates.jsonl"))
        inputs = _load_jsonl(series_file(folder, "inputs.jsonl"))
        observations = _load_jsonl(series_file(folder, "observations.jsonl"))
        t_est = [row["t"] for row in estimates]
        assert t_est == [row["t"] for row in inputs]
        assert t_est == [row["t"] for row in observations]

        if (folder / "manifest.json").is_file():
            manifest = _load_json(folder / "manifest.json")
            assert "group_id" in manifest and "model" in manifest
            for name in COMPONENT_NAMES:
                mpath = folder / "models" / f"{name}.json"
                spath = folder / "stats" / "models" / f"{name}.json"
                assert mpath.is_file(), f"{folder.name}: missing models/{name}.json"
                assert spath.is_file(), f"{folder.name}: missing stats/models/{name}.json"
                sdata = _load_json(spath)
                assert sdata.get("params"), (
                    f"{folder.name}: empty params in stats/models/{name}.json"
                )
            assert (folder / "stats" / "mission.json").is_file()
        else:
            noise = _load_json(folder / "noise.json")
            assert "centroid_std_px" in noise
            assert "n_residuals" in noise


@pytest.mark.p1
def test_p1_bad_bag_exits_nonzero(tmp_path: Path) -> None:
    """P1 bad bag exits nonzero and records the failure reason in quarantine.json."""
    bag = DATA_DIR / "bad.mcap"
    out = tmp_path / "out"
    result = subprocess.run(
        [sys.executable, "-m", "evader_py", "analyze", "--bag", str(bag), "--out", str(out)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 1
    q = _load_json(out / "quarantine.json")
    assert q["status"] == 1
    assert q["reason"]


@pytest.mark.p1
def test_p1_retry_clears_stale_quarantine(tmp_path: Path) -> None:
    """A successful P1 write into a previously quarantined folder removes quarantine.json."""
    out = tmp_path / "run_retry"
    out.mkdir()
    quarantine = out / "quarantine.json"
    quarantine.write_text(json.dumps({"status": 1, "reason": "prior failure"}) + "\n")

    write_replay_folder(
        out,
        source={"stamp": "run_retry"},
        params={},
        series={"inputs": [], "observations": [], "estimates": [], "truth": []},
        noise={},
        metrics={},
    )
    assert not quarantine.exists()
