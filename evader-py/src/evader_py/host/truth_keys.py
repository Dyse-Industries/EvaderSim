"""Body keys in sim truth rows (truth.jsonl and the bag's truth topic).

The quad's key is ``quad``. Runs recorded before 2026-12-08 call it ``iris`` (the old Gazebo
model name); ``normalize_truth_row`` renames it so every reader sees ``quad``.
"""

from __future__ import annotations

from typing import Any

QUAD_KEY = "quad"
ROVER_KEY = "rover"
LEGACY_QUAD_KEY = "iris"


def normalize_truth_row(row: dict[str, Any]) -> dict[str, Any]:
    """The row with a legacy ``iris`` body renamed to ``quad`` (in place, returned)."""
    if QUAD_KEY not in row and LEGACY_QUAD_KEY in row:
        row[QUAD_KEY] = row.pop(LEGACY_QUAD_KEY)
    return row


def is_truth_row(row: Any) -> bool:
    """Whether ``row`` (already normalized) has a sim time and both bodies."""
    return isinstance(row, dict) and "sim_time" in row and ROVER_KEY in row and QUAD_KEY in row
