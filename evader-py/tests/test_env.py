"""Installed evader-py interpreter."""

from __future__ import annotations

from evader_py.env_check import main


def test_evader_env() -> None:
    """Fail unless this venv has the evader-py install."""
    assert main() == 0
