"""Host check that a scenario drive is a goal the rover goal server can plan.

A drive is refused here only when its samples are not a goal: no waypoint away
from the spawn, a non-positive speed, or a non-finite value. Whether the rover
can follow the path is for the run to show.
"""

from __future__ import annotations

import math
from typing import Any

from evader_py.goals import enu_drive
from evader_py.guidance.plan import validate_waypoints


def drive_fault(pose: dict[str, float], content: dict[str, Any]) -> str | None:
    """Why this drive goal cannot be planned, or None when it can.

    An empty trajectory is the runner's one-leg fallback along the spawn heading.
    """
    trajectory = content.get("trajectory") or []
    speed_mps = (
        float(trajectory[0][2])
        if trajectory and len(trajectory[0]) > 2
        else float(content.get("speed_mps", content.get("v", 1.5)))
    )
    distance_m = float(content.get("distance_m", 4.0))
    east, north, speeds, _ = enu_drive(pose, trajectory, speed_mps, distance_m)
    if not all(math.isfinite(v) and v > 0.0 for v in speeds):
        return "speeds must be finite and positive"
    try:
        waypoints = validate_waypoints(east, north)
    except ValueError as exc:
        return str(exc)
    return None if len(waypoints) > 1 else "no waypoint is away from the spawn"


def scenario_drive_faults(scenario: Any) -> list[str]:
    """One fault string per ``drive_path`` goal that cannot be planned."""
    pose = dict(getattr(scenario, "pose", None) or {})
    faults: list[str] = []
    for goal in getattr(scenario, "goals", ()) or ():
        if goal.get("name") != "drive_path":
            continue
        fault = drive_fault(pose, dict(goal.get("content") or {}))
        if fault:
            faults.append(fault)
    return faults
