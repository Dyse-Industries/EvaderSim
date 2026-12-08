"""Container environment check for the installed ``evadersim`` CLI.

Outside CI this warns rather than failing so host/local test runs without an
editable install are not blocked. In CI (``CI`` or ``GITHUB_ACTIONS`` set),
missing or broken ``evadersim`` on ``PATH`` fails the test.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import warnings
from pathlib import Path

import pytest


def _in_ci() -> bool:
    return bool(os.environ.get("CI") or os.environ.get("GITHUB_ACTIONS"))


def _warn_or_fail(message: str) -> None:
    if _in_ci():
        pytest.fail(message)
    warnings.warn(message, UserWarning, stacklevel=2)


def test_evadersim_cli_on_path_from_any_dir(tmp_path: Path) -> None:
    """Verify ``evadersim`` is on PATH and runs ``--help`` from any directory."""
    binary = shutil.which("evadersim")
    if binary is None:
        _warn_or_fail(
            "evadersim is not on PATH; install with "
            "'pip install --no-build-isolation --no-deps -e sim/evadersim-py'."
        )
        return

    proc = subprocess.run(
        [binary, "--help"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0 or "usage: evadersim <verb> [args]" not in proc.stdout:
        _warn_or_fail(
            f"evadersim --help from {tmp_path} failed "
            f"(rc={proc.returncode}, stdout={proc.stdout!r}, stderr={proc.stderr!r})"
        )
