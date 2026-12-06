"""Unit tests for rover arm RC gating."""

from __future__ import annotations

import unittest

from evader_operator.channel_map import CHANNEL_COUNT, PWM_CENTER
from evader_operator.rover_arm_authority import ARM, DISARM, RELEASE, RoverArmAuthority


class RoverArmAuthorityTests(unittest.TestCase):
    """Command latch, desired_armed, and DISARM idle RC."""

    def test_desired_armed(self) -> None:
        """ARM/DISARM/RELEASE map to True/False/None."""
        auth = RoverArmAuthority()
        self.assertIsNone(auth.desired_armed())
        auth.set_command(ARM)
        self.assertTrue(auth.desired_armed())
        auth.set_command(DISARM)
        self.assertFalse(auth.desired_armed())
        auth.set_command(RELEASE)
        self.assertIsNone(auth.desired_armed())

    def test_gate_pwm_disarm_idles_sticks(self) -> None:
        """DISARM forces steer and throttle to center."""
        auth = RoverArmAuthority()
        pwm = [2000] * CHANNEL_COUNT
        auth.set_command(ARM)
        self.assertEqual(auth.gate_pwm(pwm)[0], 2000)
        auth.set_command(DISARM)
        gated = auth.gate_pwm(pwm)
        self.assertEqual(gated[0], PWM_CENTER)
        self.assertEqual(gated[2], PWM_CENTER)
        self.assertEqual(gated[7], 2000)  # other channels unchanged


if __name__ == "__main__":
    unittest.main()
