"""Host check that a scenario drive is a command the rover goal server can play.

The runner sends the same ENU samples. Each leg is a speed and a direction.
A drive is refused here only when those samples are not a command: too few
points, a non-positive speed, or a non-finite value. The shape does not have
to be exact.
"""

from __future__ import annotations

from typing import Any

from evader_py.estimation.defaults import rover_platform
from evader_py.estimation.description import model_urdf_text
from evader_py.goals import enu_drive
from evader_py.guidance.playback import playback_params, playback_schedule
from evader_py.vehicles.rover import RoverParams


def rover_playback_params(rover: str | None) -> RoverParams:
    """Playback limits from the rover's URDF, as the rover goal server reads them.

    An empty rover is the model the sim spawns by default.
    """
    return playback_params(model_urdf_text(rover_platform(rover or None).model))


def drive_fault(pose: dict[str, float], content: dict[str, Any], params: RoverParams) -> str | None:
    """Why this drive goal is not a command for ``params``, or None when it is playable.

    An empty trajectory is the runner's one-leg fallback along the spawn heading.
    """
    trajectory = content.get("trajectory") or []
    speed_mps = (
        float(trajectory[0][2])
        if trajectory and len(trajectory[0]) > 2
        else float(content.get("speed_mps", content.get("v", 1.5)))
    )
    distance_m = float(content.get("distance_m", 4.0))
    east, north, speeds, course = enu_drive(pose, trajectory, speed_mps, distance_m)
    try:
        playback_schedule(east, north, speeds, course, params)
    except ValueError as exc:
        return str(exc)
    return None


def scenario_drive_faults(scenario: Any) -> list[str]:
    """One fault string per ``drive_path`` goal that is not a command."""
    pose = dict(getattr(scenario, "pose", None) or {})
    params = rover_playback_params(getattr(scenario, "rover", None))
    faults: list[str] = []
    for goal in getattr(scenario, "goals", ()) or ():
        if goal.get("name") != "drive_path":
            continue
        fault = drive_fault(pose, dict(goal.get("content") or {}), params)
        if fault:
            faults.append(fault)
    return faults


def schedule_basis(rover: str | None) -> dict[str, float]:
    """The top speed and steer limit the rover goal server schedules with for ``rover``."""
    params = rover_playback_params(rover)
    return {
        "schedule_top_speed_mps": float(params.top_speed_mps),
        "schedule_max_steer_rad": float(params.max_steer_rad),
    }
