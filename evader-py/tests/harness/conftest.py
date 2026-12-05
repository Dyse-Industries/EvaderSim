"""Pytest fixtures and helpers for the verification harness."""

from __future__ import annotations

import json
from collections.abc import Callable
from pathlib import Path

import pytest

DATA_DIR = Path(__file__).parent / "data"


def pytest_addoption(parser: pytest.Parser) -> None:
    """Register harness root and require flags."""
    # type= only converts CLI values; the default stays as given (pytest quirk).
    parser.addoption("--harness-root", default="sim/results/analysis")
    parser.addoption("--harness-require", action="store_true", default=False)


@pytest.fixture(scope="session")
def harness_root(request: pytest.FixtureRequest) -> Path:
    """Resolve the analysis root from ``--harness-root``."""
    return Path(request.config.getoption("--harness-root"))


@pytest.fixture(scope="session")
def require_path(request: pytest.FixtureRequest) -> Callable[[Path], Path]:
    """Return path if it exists; otherwise skip (CI) or fail (--harness-require)."""
    strict = request.config.getoption("--harness-require")

    def _get(path: Path) -> Path:
        path = Path(path)
        if not path.exists():
            if strict:
                pytest.fail(f"Missing required harness artifact: {path}")
            pytest.skip(f"Artifact not present: {path}")
        return path

    return _get


def load_json(path: Path) -> dict:
    """Load one JSON object from ``path``."""
    return json.loads(path.read_text())


def load_jsonl(path: Path) -> list[dict]:
    """Load newline-delimited JSON objects from ``path``."""
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
