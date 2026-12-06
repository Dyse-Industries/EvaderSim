"""Unit tests for FollowCar rover arm command policy."""

from __future__ import annotations

import unittest

from evader_guidance.rover_arm_policy import (
    ARM,
    DISARM,
    RELEASE,
    ROVER_ARM_COMMAND,
    TRACK_ACQUIRING,
    TRACK_COASTING,
    TRACK_LOCKED,
    TRACK_LOST,
)


class RoverArmPolicy(unittest.TestCase):
    """(following, idle, track) → RoverArmCommand."""

    def test_idle_releases(self) -> None:
        """Idle server releases arm authority."""
        self.assertEqual(ROVER_ARM_COMMAND[(False, True, TRACK_LOCKED)], RELEASE)

    def test_pre_follow_disarms(self) -> None:
        """Connect/arm/takeoff/land force DISARM."""
        self.assertEqual(ROVER_ARM_COMMAND[(False, False, TRACK_LOCKED)], DISARM)

    def test_follow_locked_or_coasting_arms(self) -> None:
        """FOLLOW + LOCKED/COASTING force ARM."""
        self.assertEqual(ROVER_ARM_COMMAND[(True, False, TRACK_LOCKED)], ARM)
        self.assertEqual(ROVER_ARM_COMMAND[(True, False, TRACK_COASTING)], ARM)

    def test_follow_lost_or_acquiring_disarms(self) -> None:
        """FOLLOW without a held track forces DISARM."""
        self.assertEqual(ROVER_ARM_COMMAND[(True, False, TRACK_LOST)], DISARM)
        self.assertEqual(ROVER_ARM_COMMAND[(True, False, TRACK_ACQUIRING)], DISARM)
        self.assertEqual(ROVER_ARM_COMMAND[(True, False, None)], DISARM)


if __name__ == "__main__":
    unittest.main()
