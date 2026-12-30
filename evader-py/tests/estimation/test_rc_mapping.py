"""Rover rudder-arm corner from RC pulse widths."""

from __future__ import annotations

import unittest

from evader_py.vehicles.rover_rc_mapping import RcChannel, rudder_arm_corner

_SIM = RcChannel(1000, 1500, 2000, 30)


class RudderArmCornerTest(unittest.TestCase):
    """Throttle in the trim dead zone and steering past 4000 centidegrees right."""

    def test_full_right_at_trim_is_the_arm_corner(self) -> None:
        """PWM 2000 steering and trim throttle is the arm corner. Left is not."""
        self.assertTrue(rudder_arm_corner(2000, 1500, _SIM, _SIM))
        self.assertTrue(rudder_arm_corner(1950, 1500, _SIM, _SIM))
        self.assertFalse(rudder_arm_corner(1900, 1500, _SIM, _SIM))
        self.assertFalse(rudder_arm_corner(1000, 1500, _SIM, _SIM))

    def test_throttle_outside_the_dead_zone_is_not_an_arm(self) -> None:
        """A drive command with throttle out of the dead zone is not the corner."""
        self.assertFalse(rudder_arm_corner(2000, 1800, _SIM, _SIM))
        self.assertFalse(rudder_arm_corner(2000, 1200, _SIM, _SIM))

    def test_a_missing_pulse_is_not_a_stick(self) -> None:
        """Pulse width 0 is no receiver sample, not full deflection."""
        self.assertFalse(rudder_arm_corner(0, 1500, _SIM, _SIM))
        self.assertFalse(rudder_arm_corner(2000, 0, _SIM, _SIM))
