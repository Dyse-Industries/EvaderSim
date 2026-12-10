"""Apply FollowCar rover arm commands: force arm/disarm and idle RC on DISARM."""

from __future__ import annotations

from evader_py.rc_channels import CHANNEL_COUNT, PWM_CENTER

# Match evader_interfaces/msg/RoverArmCommand.msg
RELEASE = 0
DISARM = 1
ARM = 2

STEER_IDX = 0  # RC channel 1
THROTTLE_IDX = 2  # RC channel 3


class RoverArmAuthority:
    """Latch the goal-server command and gate outbound car RC."""

    def __init__(self) -> None:
        """Start in RELEASE (no force)."""
        self.command = RELEASE

    def set_command(self, command: int) -> None:
        """Latch one RoverArmCommand value."""
        self.command = int(command)

    def desired_armed(self) -> bool | None:
        """True to force arm, False to force disarm, None when RELEASE."""
        if self.command == ARM:
            return True
        if self.command == DISARM:
            return False
        return None

    def gate_pwm(self, pwm: list[int]) -> list[int]:
        """On DISARM, force steer/throttle idle so SITL cannot latch motion."""
        if self.command != DISARM:
            return pwm
        if len(pwm) != CHANNEL_COUNT:
            raise ValueError(f"expected {CHANNEL_COUNT} channels, got {len(pwm)}")
        out = list(pwm)
        out[STEER_IDX] = PWM_CENTER
        out[THROTTLE_IDX] = PWM_CENTER
        return out
