"""Gazebo world (ENU, quad spawned at the origin) to local NED."""

import math
from typing import Any


def enu_pose_to_ned(position: Any, orientation: Any) -> dict[str, float]:
    """N = y, e = x, d = -z, yaw_ned = pi/2 - yaw_enu. Roll/pitch kept in the model (FLU) frame."""
    q = orientation
    yaw_enu = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    yaw_ned = math.atan2(math.sin(math.pi / 2 - yaw_enu), math.cos(math.pi / 2 - yaw_enu))
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return {
        "n": round(position.y, 4),
        "e": round(position.x, 4),
        "d": round(-position.z, 4),
        "yaw_ned": round(yaw_ned, 4),
        "roll_enu": round(roll, 5),
        "pitch_enu": round(pitch, 5),
    }
