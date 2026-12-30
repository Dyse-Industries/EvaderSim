#!/usr/bin/env python
"""The quad's manual command, from the RC channels its flight controller reports.

Maps ArduCopter roll, pitch, yaw, and throttle PWM inputs using the shared
:class:`~evader_py.vehicles.rc.RcChannel` calibration.
"""

from __future__ import annotations

from evader_py.vehicles.rc import RcChannel, channel_angle


def manual_command(
    roll_pwm: float,
    pitch_pwm: float,
    throttle_pwm: float,
    yaw_pwm: float,
    roll: RcChannel,
    pitch: RcChannel,
    throttle: RcChannel,
    yaw: RcChannel,
) -> tuple[float, float, float, float]:
    """Return ``(roll, pitch, throttle, yaw)`` in ``-1..1`` from RC PWM inputs (microseconds)."""
    return (
        channel_angle(roll_pwm, roll),
        channel_angle(pitch_pwm, pitch),
        channel_angle(throttle_pwm, throttle),
        channel_angle(yaw_pwm, yaw),
    )


__all__ = ["RcChannel", "channel_angle", "manual_command"]
