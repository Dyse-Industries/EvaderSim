"""RC channel pulse-width constants and SITL UDP packet helpers."""

from __future__ import annotations

import struct

CHANNEL_COUNT = 16
PWM_MIN, PWM_CENTER, PWM_MAX = 1000, 1500, 2000
# 0 tells SITL "no change" for that channel.
PWM_UNSET = 0


def clamp(value: float, low: float, high: float) -> float:
    """Limit value to the closed interval from low to high."""
    return max(low, min(high, value))


def axis_to_pwm(value: float) -> int:
    """Map -1..1 to 1000..2000 microseconds."""
    return round(PWM_CENTER + 500 * clamp(value, -1.0, 1.0))


def rc_packet(pwm: list[int]) -> bytes:
    """Pack 16 little-endian uint16 RC pulse widths for SITL UDP input."""
    if len(pwm) != CHANNEL_COUNT:
        raise ValueError(f"expected {CHANNEL_COUNT} channels, got {len(pwm)}")
    return struct.pack("<16H", *pwm)
