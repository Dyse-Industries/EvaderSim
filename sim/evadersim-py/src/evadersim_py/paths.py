"""Installed sim assets and the directory of one raw run."""

from __future__ import annotations

import logging
import os
from pathlib import Path

log = logging.getLogger(__name__)

CONTAINER_ASSETS = "/opt/evadersim/assets"
CONTAINER_RESULTS = Path("/sim/results")
RUN_ID = "EVADER_ORCHESTRATOR_RUN_ID"
PROC_ID = "EVADER_ORCHESTRATOR_PROC_ID"
WORLD_FILE = "EVADER_ORCHESTRATOR_WORLD_FILE"
WORLD_NAME = "EVADER_ORCHESTRATOR_WORLD_NAME"
WORLD_LIGHTING = "EVADER_ORCHESTRATOR_WORLD_LIGHTING"
ROVER_NORTH = "EVADER_ORCHESTRATOR_ROVER_NORTH"
ROVER_EAST = "EVADER_ORCHESTRATOR_ROVER_EAST"
ROVER_HEADING = "EVADER_ORCHESTRATOR_ROVER_HEADING"
ROVER_MODEL = "EVADER_ORCHESTRATOR_ROVER_MODEL"
QUAD_MODEL = "EVADER_ORCHESTRATOR_QUAD_MODEL"
QUAD_ALT_M = "EVADER_ORCHESTRATOR_QUAD_ALT_M"
QUAD_ALT_COAST_M = "EVADER_ORCHESTRATOR_QUAD_ALT_COAST_M"
BAG_DIR = "EVADER_ORCHESTRATOR_BAG_DIR"
RECORD = "EVADER_ORCHESTRATOR_RECORD"
FOLLOW_DURATION_S = "EVADER_ORCHESTRATOR_FOLLOW_DURATION_S"
FPV_RELIABLE = "EVADER_ORCHESTRATOR_FPV_RELIABLE"
SWEEP_SHAPE = "EVADER_ORCHESTRATOR_SWEEP_SHAPE"
SWEEP_SIZE_M = "EVADER_ORCHESTRATOR_SWEEP_SIZE_M"
SWEEP_SPEED_MPS = "EVADER_ORCHESTRATOR_SWEEP_SPEED_MPS"
SWEEP_SEED = "EVADER_ORCHESTRATOR_SWEEP_SEED"

# Names the containers read. Compose maps each from the orchestrator variable above.
GZ_WORLD_FILE = "EVADER_GZ_WORLD_FILE"
GZ_WORLD_NAME = "EVADER_GZ_WORLD_NAME"
GZ_WORLD_LIGHTING = "EVADER_GZ_WORLD_LIGHTING"


def assets_dir() -> Path:
    """Directory of worlds, models, and SITL params shipped with this package."""
    return Path(__file__).resolve().parent / "assets"


def run_directory(results_root: Path, run_id: str) -> Path:
    """``<results_root>/runs/<run_id>``. The id is one directory name."""
    if (
        not run_id
        or run_id in {".", ".."}
        or "/" in run_id
        or "\\" in run_id
        or run_id.startswith(".")
    ):
        raise ValueError(f"run id is not a single directory name: {run_id!r}")
    return Path(results_root) / "runs" / run_id


def require_run_directory(results_root: Path | None = None) -> Path:
    """Run directory for ``EVADER_ORCHESTRATOR_RUN_ID``. Logs and exits when the id is unusable."""
    root = CONTAINER_RESULTS if results_root is None else results_root
    try:
        return run_directory(root, os.environ.get(RUN_ID, "").strip())
    except ValueError as exc:
        log.error("%s", exc)
        raise SystemExit(1) from exc
