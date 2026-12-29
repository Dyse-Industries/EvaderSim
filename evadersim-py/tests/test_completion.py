"""Shell completion installation and dynamic run-id lookup."""

import os
from pathlib import Path

import pytest

from evadersim_py import cli


@pytest.mark.parametrize(
    ("shell", "relative_path"),
    (
        ("bash", Path(".local/share/bash-completion/completions/evadersim")),
        ("zsh", Path(".zfunc/_evadersim")),
    ),
)
def test_install_completion(
    shell: str, relative_path: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Install bash and zsh completion scripts under the user's home directory."""
    monkeypatch.setattr(Path, "home", lambda: tmp_path)

    cli.main(["completion", "install", shell])

    installed = tmp_path / relative_path
    assert installed.is_file()
    assert "evadersim completion runs" in installed.read_text()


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
