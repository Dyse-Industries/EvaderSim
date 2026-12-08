"""Unit tests for rover arm command policy (always RELEASE to operator)."""

from __future__ import annotations

import unittest

from evader_guidance.rover_arm_policy import (
    RELEASE,
    TRACK_ACQUIRING,
    TRACK_COASTING,
    TRACK_LOCKED,
    TRACK_LOST,
    rover_arm_command,
)


class RoverArmPolicy(unittest.TestCase):
    """Rover remains RELEASEd to the operator across all quad states."""

    def test_all_states_release_to_operator(self) -> None:
        """Every (following, idle, track) combination emits RELEASE."""
        for following in (False, True):
            for idle in (False, True):
                for track in (None, TRACK_ACQUIRING, TRACK_LOCKED, TRACK_COASTING, TRACK_LOST):
                    self.assertEqual(rover_arm_command(following, idle, track), RELEASE)


if __name__ == "__main__":
    unittest.main()
