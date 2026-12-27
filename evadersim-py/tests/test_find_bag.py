"""evadersim play finds a bag from nothing, a run id prefix, or a path."""

import os
from pathlib import Path

import pytest

from evadersim_py import cli


def _bag(sim_dir: Path, run: str, mtime: int) -> Path:
    bag = sim_dir / "results" / "runs" / run / run
    bag.mkdir(parents=True)
    (bag / "metadata.yaml").touch()
    os.utime(bag / "metadata.yaml", (mtime, mtime))
    return bag


def test_find_bag(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Newest by default, unique prefix, path from the caller's directory; else an error."""
    new, old = _bag(tmp_path, "ab12", 200), _bag(tmp_path, "ab34", 100)
    (tmp_path / "results" / "runs" / "ff00").mkdir()  # still recording: no metadata.yaml
    assert cli._find_bag(tmp_path, cli.build_parser().parse_args(["play"]).bag) == new
    assert cli._find_bag(tmp_path, "ab3") == old
    monkeypatch.chdir(old.parent.parent)
    for raw in ("ab34", "ab34/ab34", "ab34/ab34/metadata.yaml"):
        assert cli._find_bag(tmp_path, cli._bag_arg(raw)) == old
    monkeypatch.chdir(tmp_path)
    for raw in ("ab", "ff", "zz", "/no/such/bag"):
        with pytest.raises(SystemExit):
            cli._find_bag(tmp_path, raw)
    err = capsys.readouterr().err
    assert err.index("ab12") < err.index("ab34")  # the ambiguous prefix lists its runs
