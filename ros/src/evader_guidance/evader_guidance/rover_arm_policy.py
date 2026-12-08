"""Rover arm command policy: always RELEASE to the operator until autonomous guidance."""

from __future__ import annotations

# Match evader_interfaces/msg/RoverArmCommand.msg and TrackStatus.msg.
RELEASE = 0
DISARM = 1
ARM = 2

TRACK_ACQUIRING = 0
TRACK_LOCKED = 1
TRACK_COASTING = 2
TRACK_LOST = 3


def rover_arm_command(
    following: bool | None = None,
    idle: bool | None = None,
    track_state: int | None = None,
) -> int:
    """Always RELEASE so the operator retains rover control across all quad states."""
    del following, idle, track_state
    return RELEASE
