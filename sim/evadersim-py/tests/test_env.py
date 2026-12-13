"""Installed evadersim-py interpreter."""

from __future__ import annotations

from evadersim_py.env_check import main


def test_evadersim_env() -> None:
    """Fail unless this venv has the evadersim-py install."""
    assert main() == 0
