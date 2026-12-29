"""Installed sim assets, compose orchestration paths, and raw run directories."""

from __future__ import annotations

import logging
import os
from dataclasses import dataclass
from pathlib import Path

log = logging.getLogger(__name__)

# The images install this package editable from /src/evadersim-py.
CONTAINER_ASSETS = "/src/evadersim-py/src/evadersim_py/assets"
CONTAINER_RESULTS = Path("/sim")
RESULTS_DIR_ENV = "EVADERSIM_RESULTS_DIR"

# One name per value, on the host and in the containers.
RUN_ID = "EVADER_RUN_ID"
PROC_ID = "EVADER_PROC_ID"
WORLD_FILE = "EVADER_WORLD_FILE"
WORLD_NAME = "EVADER_WORLD_NAME"
WORLD_LIGHTING = "EVADER_WORLD_LIGHTING"
ROVER_NORTH = "EVADER_ROVER_NORTH"
ROVER_EAST = "EVADER_ROVER_EAST"
ROVER_HEADING = "EVADER_ROVER_HEADING"
ROVER_MODEL = "EVADER_ROVER_MODEL"
QUAD_MODEL = "EVADER_QUAD_MODEL"
BAG_DIR = "EVADER_BAG_DIR"
RECORD = "EVADER_RECORD"
DEBUG = "EVADER_DEBUG"


@dataclass(frozen=True)
class SimPaths:
    """Resolved host directories for compose files, run results, and the repository root."""

    compose_dir: Path
    results_dir: Path
    repo_root: Path


def assets_dir() -> Path:
    """Directory of worlds, models, and SITL params shipped with this package."""
    return Path(__file__).resolve().parent / "assets"


def sim_paths() -> SimPaths:
    """Directories beside this package. ``EVADERSIM_RESULTS_DIR`` overrides ``results_dir``."""
    pkg_root = Path(__file__).resolve().parents[2]
    repo_root = pkg_root.parent
    results = os.environ.get(RESULTS_DIR_ENV, "").strip()
    return SimPaths(
        compose_dir=pkg_root / "docker",
        results_dir=Path(results).resolve() if results else repo_root / "sim",
        repo_root=repo_root,
    )


def run_directory(results_dir: Path, run_id: str) -> Path:
    """``<results_dir>/runs/<run_id>``. The id is one directory name."""
    if (
        not run_id
        or run_id in {".", ".."}
        or "/" in run_id
        or "\\" in run_id
        or run_id.startswith(".")
    ):
        raise ValueError(f"run id is not a single directory name: {run_id!r}")
    return Path(results_dir) / "runs" / run_id


def require_run_directory(results_dir: Path | None = None) -> Path:
    """Run directory for ``EVADER_RUN_ID``. Logs and exits when the id is unusable."""
    root = CONTAINER_RESULTS if results_dir is None else results_dir
    try:
        return run_directory(root, os.environ.get(RUN_ID, "").strip())
    except ValueError as exc:
        log.error("%s", exc)
        raise SystemExit(1) from exc
