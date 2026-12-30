"""Shell completion installation and dynamic run-id lookup."""

import os
from pathlib import Path

import pytest

from evadersim_py import cli


def test_completion_runs_uses_results_dir_and_orders_newest_first(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """List run IDs from EVADERSIM_RESULTS_DIR ordered newest-first by metadata mtime."""
    results_dir = tmp_path / "results"
    runs = results_dir / "runs"
    for run_id, mtime in (("old", 100), ("new", 200)):
        metadata = runs / run_id / run_id / "metadata.yaml"
        metadata.parent.mkdir(parents=True)
        metadata.touch()
        os.utime(metadata, (mtime, mtime))
    monkeypatch.setenv("EVADERSIM_RESULTS_DIR", str(results_dir))

    cli.main(["completion", "runs"])

    assert capsys.readouterr().out.splitlines() == ["new", "old"]
